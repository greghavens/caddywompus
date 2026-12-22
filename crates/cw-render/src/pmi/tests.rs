use cw_math::{Point3, Vector3};

use super::annotations::{ImportedDimension, SurfaceTexture};
use super::*;
use crate::enums::{
    HoleType, LeaderLineNotePlaneType, PmiAngleRelatorType, PmiLaySymbolType, PmiStandardType,
    PmiSurfaceTextureStandardType, PmiSurfaceTextureType, PmiType,
};
use crate::host::EntityRef;
use crate::image::PlaneFrame;

struct Host {
    entitled: bool,
}

const PLANE: PlaneFrame = PlaneFrame {
    origin: Point3::ORIGIN,
    x_axis: Vector3::X,
    y_axis: Vector3::Y,
    normal: Vector3::Z,
};

impl PmiGeometryHost for Host {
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
        if matches!(e, EntityRef::Face(3)) {
            vec![EntityRef::Face(7)]
        } else {
            Vec::new()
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
    fn annotation_entitled(&self) -> bool {
        self.entitled
    }
}

const HOST: Host = Host { entitled: true };

fn iso() -> PmiSettings {
    let mut s = PmiSettings::default();
    s.standard = PmiStandardType::Iso;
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
    assert!(
        d.set_countersink_diameter(GeometricValue::create())
            .is_err()
    );
    d.set_counterbore(2, GeometricValue::create()).unwrap();
    d.set_want_quantity_note(false);
    assert!(!d.layout.plain_text().contains("QTYNOTE"));
    d.set_through(true);
    assert!(!d.depth().has_value());
    assert!(d.set_radius(GeometricValue::create()).is_err());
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
    assert!(d.set_depth(GeometricValue::create()).is_err());
    let mut a = GeometricValue::create();
    a.set_value(1.57);
    a.tolerance.set_symmetric(0.1);
    d.set_countersink_angle(a).unwrap();
    assert!(!d.countersink_angle().tolerance.has_tolerances());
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
    assert_eq!(kinds[0], LeaderLineNotePlaneType::NormalToFace);
    assert!(kinds.contains(&LeaderLineNotePlaneType::AxisCylinderAndCone));
    assert!(l.set_annotation_plane(&HOST, 0, None).is_err());
    assert!(l.set_annotation_plane(&HOST, 1, None).is_err());
    assert!(
        l.set_annotation_plane(&HOST, 1, Some(&EntityRef::Face(8)))
            .is_err()
    );
    l.set_annotation_plane(&HOST, 1, Some(&EntityRef::Face(7)))
        .unwrap();
    assert_eq!(
        l.annotation_plane_referenced_face().unwrap(),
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
    assert!(
        l.layout
            .set_show_imported_geometry(&Host { entitled: false }, false)
            .is_err()
    );
    assert!(l.layout.set_show_imported_geometry(&HOST, true).is_err());
    l.layout.set_show_imported_geometry(&HOST, false).unwrap();
    l.layout.mark_converted();
    l.layout.set_show_imported_geometry(&HOST, true).unwrap();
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
    let folder = all
        .insert(
            PmiAnnotation::imported(
                "Import",
                PmiType::Folder,
                ImportedPmi::Folder {
                    children: vec![],
                    is_hole_note: false,
                    hole_faces: vec![],
                },
                vec![],
            ),
            None,
        )
        .unwrap();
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
    let h = all.add_hole_thread_note(&input).unwrap();
    let note = all.get(h).unwrap();
    assert_eq!(note.name(), "HoleThreadNote 1");
    assert!(note.is_parametric());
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
