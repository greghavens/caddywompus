//! The export manager and its options (design-structure.md §16).

mod common;

use common::{feature, scratch_dir};
use cw_design::export::{
    ExportFormat, ExportGeometry, ExportRequest, ExportTranslator, ExportWritten, MeshRefinement,
    MeshTolerance,
};
use cw_design::types::{IDENTITY, translation};
use cw_design::{Design, DesignResult, Document, Entity, OccurrencePath};
use cw_features::FeatureClass;

fn code<T: std::fmt::Debug>(r: DesignResult<T>) -> i32 {
    r.expect_err("the call should fail").code().value()
}

/// A translator that records what it was asked to write.
#[derive(Default)]
struct Recorder {
    path: String,
    bodies: Vec<(bool, Option<[f64; 3]>)>,
}

impl ExportTranslator for Recorder {
    fn writes(&self, format: ExportFormat) -> bool {
        format == ExportFormat::Step
    }

    fn write(&mut self, request: &ExportRequest<'_>) -> DesignResult<Option<ExportWritten>> {
        self.path.clone_from(&request.path);
        self.bodies = request
            .bodies
            .iter()
            .map(|b| {
                (
                    b.is_visible(),
                    Some([b.transform[3], b.transform[7], b.transform[11]]),
                )
            })
            .collect();
        Ok(Some(ExportWritten {
            files: vec![request.path.clone()],
            manifest: None,
        }))
    }
}

/// A design with a body in the root and one in a component placed twice.
fn assembly() -> (Design, OccurrencePath, OccurrencePath) {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    let root = d.root_component_key();
    let a = d
        .add_new_component(root, translation(5.0, 0.0, 0.0))
        .unwrap();
    d.activate_occurrence(a).unwrap();
    feature(&mut d, FeatureClass::Box, &[]);
    d.activate_root_component().unwrap();
    let c = d.occurrence_component(a).unwrap();
    let b = d
        .add_existing_component(root, c, translation(0.0, 9.0, 0.0))
        .unwrap();
    (d, a.into(), b.into())
}

#[test]
fn solid_options_check_names_and_default_to_the_root() {
    let (d, _, _) = assembly();
    assert_eq!(code(d.create_step_export_options("", None)), 3);
    assert_eq!(code(d.create_step_export_options("a<b", None)), 3);
    let o = d.create_step_export_options("part", None).unwrap();
    assert_eq!(o.format(), ExportFormat::Step);
    assert_eq!(
        o.geometry(),
        Some(&ExportGeometry::Component(d.root_component_key()))
    );
    let other = Design::new_parametric();
    let mut foreign = other.create_step_export_options("x", None).unwrap();
    assert_eq!(code(d.execute_export(&mut foreign)), 3);
}

#[test]
fn step_resolves_bodies_with_placements_and_visibility() {
    let (mut d, a, b) = assembly();
    d.set_occurrence_light_bulb(b.clone(), false).unwrap();
    let mut o = d.create_step_export_options("out", None).unwrap();
    // Without a translator the format cannot be written.
    assert_eq!(code(d.execute_export(&mut o)), 3);
    let mut rec = Recorder::default();
    assert!(d.execute_export_with(&mut o, &mut [&mut rec]).unwrap());
    assert_eq!(rec.path, "out.step");
    // The hidden instance is left out.
    assert_eq!(rec.bodies.len(), 2);
    assert!(rec.bodies.iter().all(|(v, _)| *v));
    assert!(rec.bodies.contains(&(true, Some([5.0, 0.0, 0.0]))));
    o.is_including_invisible_components = true;
    assert!(d.execute_export_with(&mut o, &mut [&mut rec]).unwrap());
    assert_eq!(rec.bodies.len(), 3);
    assert!(rec.bodies.contains(&(false, Some([0.0, 9.0, 0.0]))));
    // An occurrence is written in its context.
    d.set_export_geometry(&mut o, Some(ExportGeometry::Occurrence(a)))
        .unwrap();
    assert!(d.execute_export_with(&mut o, &mut [&mut rec]).unwrap());
    assert_eq!(rec.bodies, vec![(true, Some([5.0, 0.0, 0.0]))]);
    // A null geometry fails at export.
    d.set_export_geometry(&mut o, None).unwrap();
    assert_eq!(code(d.execute_export_with(&mut o, &mut [&mut rec])), 3);
}

#[test]
fn hidden_bodies_are_left_out_unless_included() {
    let (mut d, _, _) = assembly();
    let root = d.root_component_key();
    let body = d.component_bodies(root).unwrap()[0];
    d.set_light_bulb_on(&[Entity::Body(body)], false).unwrap();
    let mut o = d.create_step_export_options("out.stp", Some(root)).unwrap();
    let mut rec = Recorder::default();
    d.execute_export_with(&mut o, &mut [&mut rec]).unwrap();
    assert_eq!(rec.path, "out.stp");
    assert_eq!(rec.bodies.len(), 2);
    o.is_including_invisible_bodies = true;
    d.execute_export_with(&mut o, &mut [&mut rec]).unwrap();
    assert_eq!(rec.bodies.len(), 3);
}

#[test]
fn design_files_of_a_component_hold_that_component_alone() {
    let (d, a, _) = assembly();
    let dir = scratch_dir("export-c3d");
    let c = d.occurrence_component(a.clone()).unwrap();
    let name = dir.join("piece").to_string_lossy().into_owned();
    let mut o = d.create_c3d_export_options(&name, Some(c)).unwrap();
    assert!(d.execute_export(&mut o).unwrap());
    let doc = Document::open(&dir.join("piece.c3d")).unwrap();
    let root = doc.design().root_component_key();
    assert_eq!(doc.design().component_bodies(root).unwrap().len(), 1);
    assert_eq!(doc.design().all_components().len(), 1);
    assert_eq!(
        doc.design().component_id(root).unwrap(),
        d.component_id(c).unwrap()
    );
    // The whole design as an archive.
    let archive = dir.join("all.f3d").to_string_lossy().into_owned();
    let mut f = d
        .create_fusion_archive_export_options(&archive, None)
        .unwrap();
    assert!(d.execute_export(&mut f).unwrap());
    let back = Document::import_f3d(&dir.join("all.f3d")).unwrap();
    assert_eq!(back.design().all_components().len(), 2);
    // An archive writes components only.
    d.set_export_geometry(&mut f, Some(ExportGeometry::Occurrence(a)))
        .unwrap();
    assert_eq!(code(d.execute_export(&mut f)), 2);
}

#[test]
fn mesh_options_compute_tolerances_from_the_geometry() {
    let (d, a, _) = assembly();
    let root = d.root_component_key();
    let mut stl = d
        .create_stl_export_options(ExportGeometry::Component(root), "mesh")
        .unwrap();
    let m = stl.mesh().unwrap().clone();
    assert_eq!(m.mesh_refinement, MeshRefinement::Medium);
    assert_eq!(m.normal_deviation, 15.0);
    assert!(m.surface_deviation > 0.0);
    assert_eq!(m.is_binary_format, Some(true));
    // A manual tolerance makes the refinement custom.
    stl.set_tolerance(MeshTolerance::NormalDeviation, 7.0)
        .unwrap();
    assert_eq!(stl.mesh().unwrap().mesh_refinement, MeshRefinement::Custom);
    assert_eq!(
        code(stl.set_tolerance(MeshTolerance::SurfaceDeviation, -1.0)),
        3
    );
    // A preset recomputes them; custom keeps them and reports false.
    assert!(d.set_mesh_refinement(&mut stl, 0).unwrap());
    assert_eq!(stl.mesh().unwrap().normal_deviation, 10.0);
    assert!(!d.set_mesh_refinement(&mut stl, 3).unwrap());
    assert_eq!(code(d.set_mesh_refinement(&mut stl, 4)), 3);
    // Unit types: STL and OBJ accept 0 to 4, 3MF has none.
    assert!(stl.set_unit_type(4).unwrap());
    assert_eq!(code(stl.set_unit_type(5)), 3);
    let mut obj = d
        .create_obj_export_options(ExportGeometry::Occurrence(a), "o")
        .unwrap();
    assert_eq!(code(obj.set_binary_format(false)), 3);
    let mut three = d
        .create_3mf_export_options(ExportGeometry::Component(root), "t")
        .unwrap();
    assert_eq!(code(three.set_unit_type(0)), 3);
    // One file per body turns the print utility off.
    obj.set_send_to_print_utility(true).unwrap();
    obj.set_one_file_per_body(true).unwrap();
    assert!(!obj.mesh().unwrap().send_to_print_utility);
    // Sketches are not mesh geometry.
    assert_eq!(code(d.set_export_geometry(&mut obj, None)), 3);
}

#[test]
fn a_mesh_export_needs_a_name_or_a_print_utility() {
    let (d, _, _) = assembly();
    let root = d.root_component_key();
    let mut stl = d
        .create_stl_export_options(ExportGeometry::Component(root), "")
        .unwrap();
    assert_eq!(code(d.execute_export(&mut stl)), 3);
    stl.set_send_to_print_utility(true).unwrap();
    // The name check passes; no translator writes STL here.
    assert_eq!(code(d.execute_export(&mut stl)), 3);
}

#[test]
fn an_empty_component_cannot_be_measured_for_a_mesh() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = d.add_new_component(root, IDENTITY).unwrap();
    let c = d.occurrence_component(a).unwrap();
    assert_eq!(
        code(d.create_stl_export_options(ExportGeometry::Component(c), "x")),
        3
    );
}
