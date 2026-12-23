use cw_math::{Point3, Vector3};

use super::annotations::{ImportedDimension, SurfaceTexture};
use super::*;
use crate::enums::{
    HoleType, LeaderLineNotePlaneType, PmiAngleRelatorType, PmiLaySymbolType, PmiStandardType,
    PmiSurfaceTextureStandardType, PmiSurfaceTextureType, PmiType,
};
use crate::host::EntityRef;
use crate::image::PlaneFrame;

struct Host;

const PLANE: PlaneFrame = PlaneFrame {
    origin: Point3::ORIGIN,
    x_axis: Vector3::X,
    y_axis: Vector3::Y,
    normal: Vector3::Z,
};

impl PmiGeometryHost for Host {
    fn is_imperial_unit_system(&self) -> bool {
        false
    }
    fn bodies_box_diameter(&self) -> Option<f64> {
        Some(40.0)
    }
    fn document_length_unit_cm(&self) -> f64 {
        0.1
    }
    fn analyze_hole_faces(&self, faces: &[EntityRef]) -> Result<HoleFacts, FaceSetProblem> {
        match faces[0] {
            EntityRef::Face(1) => Ok(HoleFacts {
                is_hole: true,
                hole_type: Some(HoleType::Counterbore),
                quantity: 4,
                diameter: Some(0.6),
                depth: Some(2.0),
                counterbore_diameter: Some(1.1),
                counterbore_depth: Some(0.6),
                plane: Some(PLANE),
                text_point: Some(Point3::new(1.0, 1.0, 0.0)),
                ..HoleFacts::default()
            }),
            EntityRef::Face(2) => Ok(HoleFacts {
                is_hole: true,
                hole_type: Some(HoleType::Simple),
                quantity: 1,
                diameter: Some(0.5),
                is_through: true,
                is_conical_part: true,
                ..HoleFacts::default()
            }),
            EntityRef::Face(9) => Err(FaceSetProblem::ReadOnlyComponent),
            _ => Err(FaceSetProblem::NotHoleOrBoss),
        }
    }
    fn leader_geometry(&self, e: &EntityRef) -> Option<LeaderGeometryKind> {
        match e {
            EntityRef::Face(1) => Some(LeaderGeometryKind::PlanarFace),
            EntityRef::Face(3) => Some(LeaderGeometryKind::CylinderOrConeFace),
            EntityRef::Edge(5) => Some(LeaderGeometryKind::CircularEdge),
            EntityRef::Edge(6) => Some(LeaderGeometryKind::LinearEdge(Vector3::Z)),
            EntityRef::Vertex(_) => Some(LeaderGeometryKind::Vertex(Point3::new(1.0, 0.0, 0.0))),
            _ => None,
        }
    }
    fn default_target_point(&self, _e: &EntityRef) -> Point3 {
        Point3::new(1.0, 0.0, 0.0)
    }
    fn is_point_on(&self, _e: &EntityRef, p: Point3) -> bool {
        p.z == 0.0
    }
    fn is_planar_face(&self, f: &EntityRef) -> bool {
        matches!(f, EntityRef::Face(1 | 7))
    }
    fn adjacent_planar_faces(&self, e: &EntityRef) -> Vec<EntityRef> {
        if matches!(e, EntityRef::Face(3) | EntityRef::Vertex(_)) {
            vec![EntityRef::Face(7)]
        } else {
            Vec::new()
        }
    }
    fn candidate_plane_normal(
        &self,
        k: LeaderLineNotePlaneType,
        _g: &EntityRef,
        f: Option<&EntityRef>,
    ) -> Option<Vector3> {
        match (k, f) {
            (LeaderLineNotePlaneType::NormalToFace, Some(EntityRef::Face(1))) => Some(Vector3::Z),
            (LeaderLineNotePlaneType::NormalToFace, Some(EntityRef::Face(7))) => Some(Vector3::X),
            (
                LeaderLineNotePlaneType::NormalToCircularEdge
                | LeaderLineNotePlaneType::PrincipalXY,
                _,
            ) => Some(Vector3::Z),
            (LeaderLineNotePlaneType::PrincipalYZ, _) => Some(Vector3::X),
            (LeaderLineNotePlaneType::PrincipalZX, _) => Some(Vector3::Y),
            _ => None,
        }
    }
    fn annotation_plane(
        &self,
        _k: LeaderLineNotePlaneType,
        _g: &EntityRef,
        _f: Option<&EntityRef>,
        t: Point3,
    ) -> Option<PlaneFrame> {
        Some(PlaneFrame { origin: t, ..PLANE })
    }
}

const HOST: Host = Host;

fn iso() -> PmiSettings {
    let mut s = PmiSettings::default();
    s.set_pmi_standard_type(PmiStandardType::Iso);
    s
}

#[test]
fn hole_note_input_defaults_and_text() {
    assert!(HoleThreadNoteInput::new(&HOST, &iso(), &[]).is_err());
    assert_eq!(
        HoleThreadNoteInput::new(&HOST, &iso(), &[EntityRef::Face(9)])
            .unwrap_err()
            .code_value(),
        3
    );
    let input = HoleThreadNoteInput::new(&HOST, &iso(), &[EntityRef::Face(1)]).unwrap();
    let d = &input.data;
    assert!(d.is_hole_annotation());
    assert_eq!(d.quantity(), 4);
    assert!(d.is_want_quantity_note());
    assert_eq!(d.diameter().value(), 0.6);
    assert!(!d.diameter().is_overridden_value());
    assert_eq!(
        d.layout.plain_text(),
        "\u{2300}<CBDIA> x <CBDPT> U\n<QTYNOTE> \u{2300}<HDIA> x <HDPT>"
    );
    assert_eq!(d.layout.plane().unwrap(), PLANE);
}

#[test]
fn hole_note_setters_follow_the_geometry() {
    let mut input = HoleThreadNoteInput::new(&HOST, &iso(), &[EntityRef::Face(1)]).unwrap();
    let d = &mut input.data;
    let mut v = GeometricValue::create();
    v.set_value(0.65);
    d.set_diameter(v).unwrap();
    assert!(d.diameter().is_overridden_value());
    // hasValue with 0 asks for the measured value.
    let mut z = GeometricValue::create();
    z.set_has_value(true);
    d.set_depth(z).unwrap();
    assert_eq!(d.depth().value(), 2.0);
    // A guard refuses only a value with `hasValue`.
    d.set_countersink_diameter(GeometricValue::create())
        .unwrap();
    assert!(
        d.set_countersink_diameter(GeometricValue::modeled(0.9))
            .is_err()
    );
    d.set_counterbore(2, GeometricValue::create()).unwrap();
    d.set_want_quantity_note(false);
    assert!(!d.layout.plain_text().contains("QTYNOTE"));
    d.set_through(true);
    assert!(!d.depth().has_value());
    d.set_radius(GeometricValue::create()).unwrap();
    assert!(d.set_radius(GeometricValue::modeled(0.1)).is_err());
    // A shaft fit carried by the diameter replaces the shaft tolerance on the input.
    let mut fit = GeometricValue::create();
    fit.set_value(0.6);
    fit.tolerance
        .set_limits_fits_stacked(0.6, Some(""), Some("h6"))
        .unwrap();
    d.set_diameter(fit).unwrap();
    assert!(d.shaft_tolerance().has_shaft_tolerance_class());
    d.set_threaded(true).unwrap();
    assert!(input.into_note_data().is_err());
    input
        .data
        .set_thread_info(Some(ThreadInfo {
            designation: "M6x1".into(),
            ..ThreadInfo::default()
        }))
        .unwrap();
    assert!(input.into_note_data().is_ok());
}

#[test]
fn conical_segments_refuse_threads() {
    let mut input = HoleThreadNoteInput::new(&HOST, &iso(), &[EntityRef::Face(2)]).unwrap();
    let d = &mut input.data;
    assert!(d.set_threaded(true).is_err());
    assert!(d.set_threaded_through(true).is_err());
    d.set_depth(GeometricValue::create()).unwrap();
    assert!(d.set_depth(GeometricValue::modeled(1.0)).is_err());
    let mut a = GeometricValue::create();
    a.set_value(1.57);
    a.tolerance.set_symmetric(0.1);
    d.set_countersink_angle(a).unwrap();
    assert!(d.countersink_angle().tolerance.has_tolerances());
}

#[test]
fn leader_line_input_rules() {
    assert!(LeaderNoteData::new(&HOST, &EntityRef::Body(1)).is_err());
    assert!(LeaderNoteData::new(&HOST, &EntityRef::Edge(1)).is_err());
    let mut l = LeaderNoteData::new(&HOST, &EntityRef::Face(3)).unwrap();
    assert_eq!(
        l.annotation_plane_type(),
        LeaderLineNotePlaneType::AxisCylinderAndCone
    );
    assert_eq!(
        l.annotation_target_point(),
        Some(Point3::new(1.0, 0.0, 0.0))
    );
    let kinds = l.supported_annotation_plane_types(&HOST).unwrap();
    assert_eq!(kinds[0], LeaderLineNotePlaneType::NormalToCustomFace);
    assert!(kinds.contains(&LeaderLineNotePlaneType::AxisCylinderAndCone));
    assert!(l.set_annotation_plane(&HOST, 0, None).is_err());
    // A face offers no adjacent-face planes.
    assert!(
        l.set_annotation_plane(&HOST, 1, Some(&EntityRef::Face(7)))
            .is_err()
    );
    let mut v = LeaderNoteData::new(&HOST, &EntityRef::Vertex(2)).unwrap();
    assert_eq!(
        v.set_annotation_plane(&HOST, 1, None)
            .unwrap_err()
            .code_value(),
        3
    );
    assert!(
        v.set_annotation_plane(&HOST, 1, Some(&EntityRef::Face(8)))
            .is_err()
    );
    v.set_annotation_plane(&HOST, 1, Some(&EntityRef::Face(7)))
        .unwrap();
    assert_eq!(
        v.annotation_plane_referenced_face().unwrap(),
        &EntityRef::Face(7)
    );
    assert!(
        l.set_annotation_plane(&HOST, 2, Some(&EntityRef::Face(3)))
            .is_err()
    );
    assert!(l.set_annotation_plane(&HOST, 3, None).is_err());
    l.set_annotation_plane(&HOST, 5, None).unwrap();
    assert!(l.annotation_plane_referenced_face().is_err());
    assert!(
        l.set_annotation_target_point(&HOST, Point3::new(0.0, 0.0, 1.0))
            .is_err()
    );
    l.set_annotation_target_point(&HOST, Point3::new(2.0, 2.0, 0.0))
        .unwrap();
    assert_eq!(l.plane().unwrap().origin, Point3::new(2.0, 2.0, 0.0));
    let mut v = LeaderNoteData::new(&HOST, &EntityRef::Vertex(4)).unwrap();
    assert!(
        v.set_annotation_target_point(&HOST, Point3::new(1.0, 1.0, 0.0))
            .is_err()
    );
    v.set_annotation_target_point(&HOST, Point3::new(1.0, 0.0, 0.0))
        .unwrap();
    assert!(v.set_geometries(&HOST, &[]).is_err());
    assert_eq!(
        LeaderNoteData::new(&HOST, &EntityRef::Edge(5))
            .unwrap()
            .annotation_plane_type(),
        LeaderLineNotePlaneType::NormalToCircularEdge
    );
}

#[test]
fn show_imported_geometry_rules() {
    let mut l = LeaderNoteData::new(&HOST, &EntityRef::Face(1)).unwrap();
    // Never withheld behind an entitlement: turning it off always succeeds.
    l.layout.set_show_imported_geometry(false).unwrap();
    assert!(l.layout.set_show_imported_geometry(true).is_err());
    l.layout.mark_converted();
    l.layout.set_show_imported_geometry(true).unwrap();
    assert!(
        l.layout
            .set_annotation_text_point(Point3::new(f64::NAN, 0.0, 0.0))
            .is_err()
    );
}

fn texture() -> SurfaceTexture {
    SurfaceTexture {
        surface_texture_type: PmiSurfaceTextureType::ALL[0],
        standard: PmiSurfaceTextureStandardType::ALL[0],
        has_roughness: true,
        roughness: 1.6,
        has_roughness_limits: false,
        minimum_roughness: 0.4,
        maximum_roughness: 3.2,
        lay_symbol_type: PmiLaySymbolType::ALL[0],
        has_processing_allowance: false,
        processing_allowance: 0.1,
        has_processing_allowance_tolerances: false,
        processing_allowance_lower_tolerance: 0.0,
        processing_allowance_upper_tolerance: 0.0,
        machine_method: String::new(),
        is_modifier: false,
        cutoff: annotations::PmiRoughness::default(),
        secondary_roughness: annotations::PmiRoughness::default(),
        tertiary_roughness: annotations::PmiRoughness::default(),
        waviness: annotations::PmiRoughness::default(),
    }
}

#[test]
fn imported_pmi_and_queries() {
    let mut all = PmiAnnotations::default();
    let mut import = PmiAnnotation::imported(
        "Import",
        PmiType::Folder,
        ImportedPmi::Folder {
            children: vec![],
            is_hole_note: false,
            hole_faces: vec![],
        },
        vec![],
    );
    import.is_geometry_group = true;
    let folder = all.insert(import, None).unwrap();
    let st = all
        .insert(
            PmiAnnotation::imported(
                "Ra",
                PmiType::SurfaceTexture,
                ImportedPmi::SurfaceTexture(Box::new(texture())),
                vec![EntityRef::Face(4)],
            ),
            Some(folder),
        )
        .unwrap();
    let PmiKind::Imported(ImportedPmi::SurfaceTexture(t)) = &all.get(st).unwrap().kind else {
        panic!()
    };
    assert_eq!(t.roughness().unwrap(), 1.6);
    assert_eq!(t.minimum_roughness().unwrap_err().code_value(), 3);
    assert!(t.processing_allowance().is_err());
    assert_eq!(t.cutoff.value(), 0.0);
    assert_eq!(all.count(), 2);
    assert_eq!(all.view_count(Some(PmiClass::ImportedSurfaceTextures)), 1);
    assert_eq!(
        all.item(Some(PmiClass::ImportedSurfaceTextures), 0)
            .unwrap(),
        st
    );
    assert!(all.item(None, 2).is_err());
    assert!(all.item_by_name(None, "").is_err());
    assert_eq!(all.item_by_name(None, "Ra").unwrap(), st);
    assert!(all.items_by_types(None, &[]).is_err());
    assert!(all.items_by_types(None, &[99]).is_err());
    assert_eq!(all.items_by_types(None, &[37]).unwrap(), vec![st]);
    assert!(all.items_by_entities(None, &[], &[]).is_err());
    assert_eq!(
        all.items_by_entities(None, &[EntityRef::Face(4)], &[])
            .unwrap(),
        vec![st]
    );
    assert!(
        all.items_by_entities(Some(PmiClass::HoleThreadNotes), &[EntityRef::Edge(1)], &[])
            .is_err()
    );
    assert_eq!(all.contained_pmi(folder).unwrap(), vec![st]);
    let a = all.get(st).unwrap().clone();
    assert!(a.is_visible(&all, true, true));
    all.get_mut(folder).unwrap().is_light_bulb_on = false;
    assert!(!all.get(st).unwrap().is_visible(&all, true, true));
    let a2 = all.get_mut(st).unwrap();
    assert!(!a2.set_suppressed(true));
    assert!(!a.is_suppressed());
    all.delete(folder).unwrap();
    assert_eq!(all.count(), 0);
}

#[test]
fn created_notes_and_conversion() {
    let settings = iso();
    let mut all = PmiAnnotations::default();
    let input = HoleThreadNoteInput::new(&HOST, &settings, &[EntityRef::Face(1)]).unwrap();
    let h = all
        .add_hole_thread_note(&HOST, &mut PmiSettings::default(), &input)
        .unwrap();
    let note = all.get(h).unwrap();
    assert_eq!(note.name(), "HoleThreadNote 1");
    assert!(note.is_parametric(false));
    assert!(!note.is_parametric(true));
    assert!(all.convert_imported(&HOST, &settings, h).is_err());
    let dim = ImportedDimension {
        nominal_distance: GeometricValue::modeled(0.6),
        shaft_tolerance: None,
        angle_relator_type: PmiAngleRelatorType::ALL[0],
        is_hole_annotation: true,
        hole_type: Some(HoleType::Counterbore),
        hole_faces: vec![EntityRef::Face(1)],
    };
    assert!(dim.shaft_tolerance().is_err());
    let d = all
        .insert(
            PmiAnnotation::imported(
                "D1",
                PmiType::DiameterDimension,
                ImportedPmi::Dimension(Box::new(dim)),
                vec![],
            ),
            None,
        )
        .unwrap();
    let c = all.convert_imported(&HOST, &settings, d).unwrap();
    assert!(all.get(d).is_err());
    let PmiKind::HoleThreadNote(data) = &all.get(c).unwrap().kind else {
        panic!()
    };
    assert!(data.layout.has_imported_geometry());
    assert_eq!(all.get(c).unwrap().name(), "HoleThreadNote 2");
    let g = all
        .insert(
            PmiAnnotation::imported("G", PmiType::Unknown, ImportedPmi::Generic, vec![]),
            None,
        )
        .unwrap();
    assert_eq!(
        all.convert_imported(&HOST, &settings, g)
            .unwrap_err()
            .code_value(),
        5
    );
    let target = all
        .insert(
            PmiAnnotation::imported(
                "T",
                PmiType::Flatness,
                ImportedPmi::Graphical,
                vec![EntityRef::Face(1)],
            ),
            None,
        )
        .unwrap();
    let n = all
        .insert(
            PmiAnnotation::imported(
                "N",
                PmiType::Note,
                ImportedPmi::Note {
                    note: "x".into(),
                    reference: Some(target),
                },
                vec![],
            ),
            None,
        )
        .unwrap();
    let ll = all.convert_imported(&HOST, &settings, n).unwrap();
    assert_eq!(all.get(ll).unwrap().pmi_type(), PmiType::Note);
    assert!(all.set_name(ll, "").is_err());
    all.get_mut(ll).unwrap().is_deletable = false;
    assert!(all.delete(ll).is_err());
}

#[test]
fn hole_note_folder_members_convert_only_as_a_folder() {
    let settings = iso();
    let mut all = PmiAnnotations::default();
    let f = all
        .insert(
            PmiAnnotation::imported(
                "Hole",
                PmiType::HoleNote,
                ImportedPmi::Folder {
                    children: vec![],
                    is_hole_note: true,
                    hole_faces: vec![EntityRef::Face(1)],
                },
                vec![],
            ),
            None,
        )
        .unwrap();
    let member = all
        .insert(
            PmiAnnotation::imported(
                "n",
                PmiType::Note,
                ImportedPmi::Note {
                    note: "x".into(),
                    reference: None,
                },
                vec![],
            ),
            Some(f),
        )
        .unwrap();
    assert_eq!(
        all.convert_imported(&HOST, &settings, member)
            .unwrap_err()
            .code_value(),
        3
    );
    let c = all.convert_imported(&HOST, &settings, f).unwrap();
    assert_eq!(all.count(), 1);
    assert_eq!(all.get(c).unwrap().pmi_type(), PmiType::HoleNote);
}

#[test]
fn refused_conversion_and_insert_leave_the_collection_unchanged() {
    let settings = iso();
    let mut all = PmiAnnotations::default();
    // A reference without referenced entities cannot be converted.
    let bare = all
        .insert(
            PmiAnnotation::imported("T", PmiType::Flatness, ImportedPmi::Graphical, vec![]),
            None,
        )
        .unwrap();
    let n = all
        .insert(
            PmiAnnotation::imported(
                "N",
                PmiType::Note,
                ImportedPmi::Note {
                    note: "x".into(),
                    reference: Some(bare),
                },
                vec![],
            ),
            None,
        )
        .unwrap();
    let before: Vec<(PmiId, String)> = snapshot(&all);
    assert_eq!(
        all.convert_imported(&HOST, &settings, n)
            .unwrap_err()
            .code_value(),
        3
    );
    // A non-folder parent is refused without consuming an id.
    let refused = all.insert(
        PmiAnnotation::imported("C", PmiType::Note, ImportedPmi::Graphical, vec![]),
        Some(bare),
    );
    assert_eq!(refused.unwrap_err().code_value(), 3);
    let after: Vec<(PmiId, String)> = snapshot(&all);
    assert_eq!(before, after);
    let next = all
        .insert(
            PmiAnnotation::imported("D", PmiType::Note, ImportedPmi::Graphical, vec![]),
            None,
        )
        .unwrap();
    assert_eq!(next, PmiId(n.0 + 1));
    // The refused conversion consumed no note name: the first successful one is note 1,
    // and it replaces its original.
    let target = all
        .insert(
            PmiAnnotation::imported(
                "T2",
                PmiType::Flatness,
                ImportedPmi::Graphical,
                vec![EntityRef::Face(1)],
            ),
            None,
        )
        .unwrap();
    let ok = all
        .insert(
            PmiAnnotation::imported(
                "N2",
                PmiType::Note,
                ImportedPmi::Note {
                    note: "y".into(),
                    reference: Some(target),
                },
                vec![],
            ),
            None,
        )
        .unwrap();
    let count = all.count();
    let converted = all.convert_imported(&HOST, &settings, ok).unwrap();
    assert_eq!(all.get(converted).unwrap().name(), "LeaderLineNote 1");
    assert!(all.get(ok).is_err());
    assert_eq!(all.count(), count);
}

#[test]
fn settings_defaults_and_first_annotation_seeding() {
    let mut s = PmiSettings::default();
    assert_eq!(s.pmi_standard_type(false), PmiStandardType::Iso);
    assert_eq!(s.pmi_standard_type(true), PmiStandardType::Asme);
    assert_eq!(s.annotation_size(), 3.0);
    assert!(s.use_automatic_annotation_size());
    assert_eq!(s.default_tolerance(), 0.01);
    assert_eq!(s.default_precision(), 3);
    assert!(s.is_leading_zero_shown);
    assert!(!s.is_trailing_zero_shown);
    let d = DisplaySettings::create(UnitDisplayPreferences::default());
    assert_eq!(d.precision(), 3);
    assert!(d.has_leading_zeros && !d.has_trailing_zeros && !d.has_unit_abbreviation);
    // The first annotation seeds the size from the design: 2.5 % of a 40 cm box in mm.
    let mut all = PmiAnnotations::default();
    let input = HoleThreadNoteInput::new(&HOST, &iso(), &[EntityRef::Face(1)]).unwrap();
    all.add_hole_thread_note(&HOST, &mut s, &input).unwrap();
    assert_eq!(s.annotation_size(), 1.0);
    assert!(s.use_automatic_annotation_size());
    s.set_annotation_size(2.0).unwrap();
    assert!(!s.use_automatic_annotation_size());
    let leader = LeaderNoteData::new(&HOST, &EntityRef::Face(1)).unwrap();
    all.add_leader_line_note(&HOST, &mut s, &leader).unwrap();
    assert_eq!(s.annotation_size(), 2.0);
    assert!(!s.use_automatic_annotation_size());
    s.set_use_automatic_annotation_size(true);
    assert_eq!(s.annotation_size(), 1.0);
}

#[test]
fn automatic_annotation_size_rounding() {
    assert_eq!(automatic_annotation_size(None, 0.1), 0.5);
    // 1.4 mm keeps its tenth inside 1..2; 7.3 mm rounds to the half 7.5, 7.2 mm to 7.
    assert!((automatic_annotation_size(Some(5.6), 0.1) - 0.14).abs() < 1e-15);
    assert!((automatic_annotation_size(Some(29.2), 0.1) - 0.75).abs() < 1e-15);
    assert!((automatic_annotation_size(Some(28.8), 0.1) - 0.7).abs() < 1e-15);
}

#[test]
fn tolerance_storage() {
    let mut t = GeometricValueTolerance::create();
    t.set_symmetric(0.1);
    assert_eq!((t.lower_tolerance(), t.upper_tolerance()), (-0.1, 0.1));
    t.set_symmetric(-0.1);
    assert_eq!((t.lower_tolerance(), t.upper_tolerance()), (0.1, -0.1));
    t.set_limits_stacked(5.9, 6.1);
    assert_eq!((t.lower_tolerance(), t.upper_tolerance()), (5.9, 6.1));
    t.set_limits_stacked(-1.0, -2.0);
    assert_eq!((t.lower_tolerance(), t.upper_tolerance()), (-1.0, -2.0));
    t.set_has_tolerances(false);
    assert!(!t.has_tolerances());
    assert_eq!(
        t.tolerance_type(),
        crate::enums::PmiToleranceType::LimitsStacked
    );
}

#[test]
fn plain_text_symbols_and_line_break() {
    use crate::enums::PmiSymbolType as S;
    let expected = [
        (S::Diameter, "\u{2300}"),
        (S::Tolerance, "\u{00B1}"),
        (S::Degrees, "\u{00B0}"),
        (S::Squareness, "\u{25A1}"),
        (S::CenterLine, "\u{2104}"),
        (S::Position, "\u{2316}"),
        (S::Counterbore, "\u{2334}"),
        (S::Countersink, "\u{2335}"),
        (S::Depth, "\u{21A7}"),
        (S::ConicalTaper, "\u{2332}"),
        (S::Slope, "\u{2333}"),
        (S::NotEqual, "\u{2260}"),
        (S::Envelope, "\u{24BA}"),
        (S::FreeState, "\u{24BB}"),
        (S::LeastMaterialCondition, "\u{24C1}"),
        (S::MaximumMaterialCondition, "\u{24C2}"),
        (S::ProjectedTolerance, "\u{24C5}"),
        (S::Straightness, "\u{23E4}"),
        (S::Cylindricity, "\u{232D}"),
        (S::Angularity, "\u{2220}"),
        (S::Symmetry, "\u{232F}"),
        (S::Flatness, "\u{23E5}"),
        (S::LineProfile, "\u{2312}"),
        (S::Perpendicularity, "\u{27C2}"),
        (S::Concentricity, "\u{25CE}"),
        (S::TotalRunout, "\u{2330}"),
        (S::Circularity, "\u{25EF}"),
        (S::SurfaceProfile, "\u{2313}"),
        (S::Parallelism, "\u{2225}"),
        (S::CircularRunout, "\u{2197}"),
    ];
    for (k, g) in expected {
        assert_eq!(segments::plain_text(&[PmiSegment::Symbol(k)]), g, "{k:?}");
    }
    let text = segments::plain_text(&[
        PmiSegment::Symbol(S::Diameter),
        PmiSegment::Text("6".into()),
        PmiSegment::LineBreak,
        PmiSegment::Symbol(S::Depth),
    ]);
    assert_eq!(text, "\u{2300}6\n\u{21A7}");
}

#[test]
fn queries_listing_tree_order_and_suppression() {
    let folder_of = |name: &str| {
        PmiAnnotation::imported(
            name,
            PmiType::Folder,
            ImportedPmi::Folder {
                children: vec![],
                is_hole_note: false,
                hole_faces: vec![],
            },
            vec![],
        )
    };
    let tex_of = |name: &str, t: SurfaceTexture| {
        PmiAnnotation::imported(
            name,
            PmiType::SurfaceTexture,
            ImportedPmi::SurfaceTexture(Box::new(t)),
            vec![EntityRef::Face(4)],
        )
    };
    let mut all = PmiAnnotations::default();
    let folder = all.insert(folder_of("F"), None).unwrap();
    let b = all.insert(tex_of("B", texture()), None).unwrap();
    let mut tex = texture();
    tex.has_processing_allowance = true;
    let a = all.insert(tex_of("A", tex), Some(folder)).unwrap();
    // A plain folder's contents stay out of the listing.
    assert_eq!(all.count(), 2);
    assert_eq!(snapshot(&all), vec![(folder, "F".into()), (b, "B".into())]);
    assert!(all.item_by_name(None, "A").is_err());
    assert_eq!(all.view_count(Some(PmiClass::ImportedSurfaceTextures)), 1);
    // The tree queries walk every folder, depth first.
    assert_eq!(
        all.items_by_entities(None, &[EntityRef::Face(4)], &[])
            .unwrap(),
        vec![a, b]
    );
    assert_eq!(
        all.items_by_types(None, &[PmiType::SurfaceTexture.value()])
            .unwrap(),
        vec![a, b]
    );
    // A folder that groups by geometry keeps its contents listed, right after it.
    let mut grouped = PmiAnnotations::default();
    let mut g = folder_of("G");
    g.is_geometry_group = true;
    let g = grouped.insert(g, None).unwrap();
    let y = grouped.insert(tex_of("Y", texture()), None).unwrap();
    let x = grouped.insert(tex_of("X", texture()), Some(g)).unwrap();
    assert_eq!(grouped.count(), 3);
    assert_eq!(
        snapshot(&grouped),
        vec![(g, "G".into()), (x, "X".into()), (y, "Y".into())]
    );
    // Imported PMI has no feature: suppressing it changes nothing and returns false.
    assert!(!all.get_mut(a).unwrap().set_suppressed(true));
    assert!(!all.get(a).unwrap().is_suppressed());
    let PmiKind::Imported(ImportedPmi::SurfaceTexture(t)) = &all.get(a).unwrap().kind else {
        panic!()
    };
    assert_eq!(t.processing_allowance().unwrap(), 0.1);
}

#[test]
fn leader_default_planes_supported_types_and_text_point() {
    use LeaderLineNotePlaneType as T;
    let plane_of = |e: EntityRef| {
        let l = LeaderNoteData::new(&HOST, &e).unwrap();
        (
            l.annotation_plane_type(),
            l.supported_annotation_plane_types(&HOST).unwrap(),
        )
    };
    // A planar face's own plane comes first; the principal plane parallel to it is dropped.
    assert_eq!(
        plane_of(EntityRef::Face(1)),
        (
            T::NormalToFace,
            vec![
                T::NormalToFace,
                T::NormalToCustomFace,
                T::PrincipalYZ,
                T::PrincipalZX
            ]
        )
    );
    let face = LeaderNoteData::new(&HOST, &EntityRef::Face(1)).unwrap();
    assert_eq!(
        face.annotation_plane_referenced_face().unwrap(),
        &EntityRef::Face(1)
    );
    assert_eq!(
        plane_of(EntityRef::Face(3)),
        (
            T::AxisCylinderAndCone,
            vec![
                T::NormalToCustomFace,
                T::AxisCylinderAndCone,
                T::PrincipalXY,
                T::PrincipalYZ,
                T::PrincipalZX
            ]
        )
    );
    // A circular edge offers only the plane normal to it.
    assert_eq!(
        plane_of(EntityRef::Edge(5)),
        (
            T::NormalToCircularEdge,
            vec![T::NormalToCustomFace, T::NormalToCircularEdge]
        )
    );
    // A straight edge along Z drops the XY plane.
    assert_eq!(
        plane_of(EntityRef::Edge(6)),
        (
            T::PrincipalYZ,
            vec![T::NormalToCustomFace, T::PrincipalYZ, T::PrincipalZX]
        )
    );
    // A vertex offers its adjacent planar faces first; YZ is parallel to the face and dropped.
    assert_eq!(
        plane_of(EntityRef::Vertex(2)),
        (
            T::NormalToFace,
            vec![
                T::NormalToFace,
                T::NormalToCustomFace,
                T::PrincipalXY,
                T::PrincipalZX
            ]
        )
    );
    // A plane normal to a custom face survives a change of geometry.
    let mut l = LeaderNoteData::new(&HOST, &EntityRef::Face(3)).unwrap();
    l.set_annotation_plane(
        &HOST,
        T::NormalToCustomFace.value(),
        Some(&EntityRef::Face(1)),
    )
    .unwrap();
    l.set_geometries(&HOST, &[EntityRef::Face(1)]).unwrap();
    assert_eq!(l.annotation_plane_type(), T::NormalToCustomFace);
    // A first geometry that is not a face, edge or vertex, or has no plane, is an internal
    // error; the geometries stay stored.
    let err = l.set_geometries(&HOST, &[EntityRef::Body(1)]).unwrap_err();
    assert_eq!(err.code_value(), 2);
    assert_eq!(l.geometries(), &[EntityRef::Body(1)]);
    assert_eq!(
        LeaderNoteData::new(&HOST, &EntityRef::Edge(9))
            .unwrap_err()
            .code_value(),
        2
    );
    assert_eq!(l.set_geometries(&HOST, &[]).unwrap_err().code_value(), 3);
    // The text point must lie on the plane and follows it.
    let mut l = LeaderNoteData::new(&HOST, &EntityRef::Face(1)).unwrap();
    assert_eq!(
        l.layout.annotation_text_point().unwrap_err().code_value(),
        3
    );
    let off = Point3::new(0.0, 0.0, 5.0);
    assert_eq!(
        l.layout
            .set_annotation_text_point(off)
            .unwrap_err()
            .code_value(),
        3
    );
    let on = Point3::new(3.0, 2.0, 0.0);
    l.layout.set_annotation_text_point(on).unwrap();
    assert_eq!(l.layout.annotation_text_point().unwrap(), on);
    l.set_annotation_target_point(&HOST, Point3::new(2.0, 0.0, 0.0))
        .unwrap();
    assert_eq!(
        l.layout.annotation_text_point().unwrap(),
        Point3::new(4.0, 2.0, 0.0)
    );
}

#[test]
fn hole_note_inputs_follow_the_resolved_rules() {
    // A new input always wants the quantity note, whatever the hole count; a basic
    // tolerance on the diameter is accepted; a created note is parametric unless the
    // design is direct-modelling; ASME user text keyed by the radius text follows the
    // radius.
    let mut input = HoleThreadNoteInput::new(&HOST, &iso(), &[EntityRef::Face(1)]).unwrap();
    assert!(input.data.is_want_quantity_note());
    let mut basic = GeometricValue::create();
    basic.set_value(0.6);
    basic.tolerance.set_basic();
    input.data.set_diameter(basic).unwrap();
    assert_eq!(
        input.data.diameter().tolerance.tolerance_type(),
        crate::enums::PmiToleranceType::Basic
    );
    let mut all = PmiAnnotations::default();
    let id = all
        .add_hole_thread_note(&HOST, &mut PmiSettings::default(), &input)
        .unwrap();
    assert!(all.get(id).unwrap().is_parametric(false));
    assert!(!all.get(id).unwrap().is_parametric(true));
    let single = HoleThreadNoteInput::new(&HOST, &iso(), &[EntityRef::Face(2)]).unwrap();
    assert!(single.data.is_want_quantity_note());
    let mut user = hole_text::UserText::new();
    user.insert(" R&lt;RAD&gt;".into(), " typ".into());
    let p = hole_text::HoleNoteTextParameters {
        has_nominal_diameter: true,
        has_radius: true,
        ..hole_text::HoleNoteTextParameters::default()
    };
    let t = hole_text::generate_hole_note(PmiStandardType::Asme, &p, &user);
    assert_eq!(t, "\u{2300}&lt;HDIA&gt; R&lt;RAD&gt; typ");
}

#[test]
fn iso286_cells_match_the_product_database() {
    // (hole?, code, size in mm, lower, upper), compared within 1e-4 mm as the product's
    // own database check does.
    let cells: [(bool, &str, f64, f64, f64); 14] = [
        (true, "H7", 10.0, 0.0, 0.015),
        (false, "h6", 10.0, -0.009, 0.0),
        (true, "H7", 50.0, 0.0, 0.025),
        (false, "h6", 50.0, -0.016, 0.0),
        (true, "H7", 1280.0, 0.0, 0.125),
        (false, "h6", 1280.0, -0.078, 0.0),
        (true, "H18", 2400.0, 0.0, 28.0),
        (false, "h18", 2400.0, -28.0, 0.0),
        (true, "G6", 387.0, 0.018, 0.054),
        (false, "h7", 387.0, -0.057, 0.0),
        (true, "K4", 2400.0, -0.055, 0.0),
        (false, "f16", 2400.0, -11.13, -0.13),
        (true, "P6", 48.0, -0.037, -0.021),
        (false, "p1", 48.0, 0.026, 0.0275),
    ];
    let near = |a: f64, b: f64| (a - b).abs() < 1e-4;
    for (hole, code, size, lower, upper) in cells {
        let (lo, up) = if hole {
            (
                iso286::hole_lower_tolerance(code, size),
                iso286::hole_upper_tolerance(code, size),
            )
        } else {
            (
                iso286::shaft_lower_tolerance(code, size),
                iso286::shaft_upper_tolerance(code, size),
            )
        };
        assert!(
            near(lo, lower) && near(up, upper),
            "{code} {size}: {lo} {up}"
        );
    }
    assert!(iso286::is_over_max_support_size(10000.1));
    assert!(!iso286::is_over_max_support_size(10000.0));
    assert!(!iso286::is_valid_hole_tolerance("nan", 24.0));
    assert!(!iso286::is_valid_shaft_tolerance("nan", 24.0));
    assert!(iso286::is_valid_shaft_tolerance("k16", 14.0));
}

fn snapshot(all: &PmiAnnotations) -> Vec<(PmiId, String)> {
    (0..all.count())
        .map(|i| {
            let id = all.item(None, i32::try_from(i).unwrap()).unwrap();
            (id, all.get(id).unwrap().name().to_owned())
        })
        .collect()
}
