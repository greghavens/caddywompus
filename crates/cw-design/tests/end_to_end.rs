//! End to end: create a design, add features, edit a parameter, recompute, roll the
//! marker, save, reload and compare; then export to `.f3d`, import and compare again.

mod common;

use std::cell::RefCell;
use std::rc::Rc;

use common::{close, feature, item_names, param, scratch_dir};
use cw_design::{Design, DesignEvent, Document, HealthState, Snapshot, ValueInput, last_error};
use cw_features::FeatureClass;

#[test]
fn build_edit_roll_save_reload_export_import() {
    let dir = scratch_dir("e2e");
    let mut design = Design::new_parametric();
    let events = Rc::new(RefCell::new(Vec::new()));
    let sink = Rc::clone(&events);
    design.subscribe(move |e| sink.borrow_mut().push(e.clone()));

    // A user parameter drives a box and an extrude.
    let width = design
        .add_user_parameter(
            "width",
            &ValueInput::Expression("20".into()),
            "mm",
            "base width",
        )
        .expect("user parameter");
    let boxed = feature(
        &mut design,
        FeatureClass::Box,
        &["width", "width / 2", "5 mm"],
    );
    let sketch = design.add_sketch(None).expect("sketch");
    let dim = design
        .add_sketch_dimension(sketch, "width + 1 mm")
        .expect("dimension");
    let extrude = feature(&mut design, FeatureClass::Extrude, &["d2 * 2", "0 deg"]);
    assert_eq!(
        item_names(&design),
        ["BoxPrimitive1", "Sketch1", "Extrude1"]
    );
    assert_eq!(design.marker_position().unwrap(), 3);

    // Everything computed once and is healthy; the box made a body.
    for k in [boxed, sketch, extrude] {
        assert_eq!(
            design.health_state(k).unwrap(),
            HealthState::HealthyFeatureHealthState
        );
    }
    assert!(design.has_bodies());
    let (values, computed) = design.computed_values(extrude).unwrap();
    assert_eq!(computed, 1);
    // d2 is the box's first parameter (the user parameter consumed d1): width = 2 cm, so the extrude distance is 4 cm.
    close(values[0].1, 4.0);

    // Editing the user parameter recomputes the box, the sketch and the extrude.
    let before: Vec<u64> = [boxed, sketch, extrude]
        .iter()
        .map(|k| design.computed_values(*k).unwrap().1)
        .collect();
    design.set_parameter_expression(width, "30").expect("edit");
    close(design.parameter_value(width).unwrap(), 3.0);
    close(design.parameter_value(dim).unwrap(), 3.1);
    let after: Vec<u64> = [boxed, sketch, extrude]
        .iter()
        .map(|k| design.computed_values(*k).unwrap().1)
        .collect();
    assert_eq!(after, before.iter().map(|c| c + 1).collect::<Vec<_>>());
    close(design.computed_values(extrude).unwrap().0[0].1, 6.0);
    // The feature layer's registry follows in internal units.
    let fid = design.feature_id(boxed).unwrap();
    let pid = design.root_component().feature(fid).unwrap().parameters()[0];
    assert_eq!(
        design.root_component().param(pid).unwrap().expression(),
        "3 cm"
    );

    // Roll the marker back before the extrude, edit, and roll forward: the rolled-back
    // entry computes only when the marker passes it again.
    design.set_marker_position(2).expect("roll back");
    assert!(design.is_rolled_back(extrude).unwrap());
    assert_eq!(
        design.health_state(extrude).unwrap(),
        HealthState::RolledBackFeatureHealthState
    );
    let extrude_count = design.computed_values(extrude).unwrap().1;
    design
        .set_parameter_expression(width, "40")
        .expect("edit while rolled back");
    assert_eq!(design.computed_values(extrude).unwrap().1, extrude_count);
    design.move_to_end().expect("roll forward");
    assert_eq!(
        design.computed_values(extrude).unwrap().1,
        extrude_count + 1
    );
    close(design.computed_values(extrude).unwrap().0[0].1, 8.0);
    design
        .set_marker_position(2)
        .expect("leave rolled back for the save");

    // Save, reload, compare.
    let path = dir.join("part.c3d");
    let expected = Snapshot::of(&design);
    let mut doc = Document::new(design);
    assert!(doc.is_dirty());
    assert_eq!(doc.save_as(&path, "first").expect("save"), 1);
    assert!(!doc.is_dirty());
    drop(doc);
    let doc = Document::open(&path).expect("reload");
    assert!(!doc.is_dirty());
    assert_eq!(Snapshot::of(doc.design()), expected);
    let reloaded = doc.design();
    assert_eq!(reloaded.marker_position().unwrap(), 2);
    let w = param(reloaded, "width");
    assert_eq!(reloaded.parameter_expression(w).unwrap(), "40 mm");
    assert_eq!(reloaded.parameter_comment(w).unwrap(), "base width");

    // A second version, then the first version is still readable.
    let mut doc = doc;
    doc.design_mut().move_to_end().expect("roll forward");
    let p = param(doc.design(), "width");
    doc.design_mut().set_parameter_value(p, 5.0).expect("value");
    assert!(doc.is_dirty());
    assert_eq!(doc.save("second").expect("save"), 2);
    // Saving an unchanged document writes no version and fires no event.
    let saved = std::rc::Rc::new(std::cell::Cell::new(0));
    let seen = saved.clone();
    doc.design_mut().subscribe(move |e| {
        if matches!(e, cw_design::DesignEvent::DocumentSaved { .. }) {
            seen.set(seen.get() + 1);
        }
    });
    assert!(!doc.is_dirty());
    assert_eq!(doc.save("unchanged").expect("save"), 2);
    assert_eq!(saved.get(), 0);
    assert_eq!(
        doc.versions().unwrap(),
        vec![(1, "first".to_owned()), (2, "second".to_owned())]
    );
    // A never-saved document cannot be saved in place.
    assert_eq!(
        Document::new(Design::new_parametric())
            .save("none")
            .expect_err("never saved")
            .code()
            .value(),
        3
    );
    let second = Snapshot::of(doc.design());
    drop(doc);
    let v1 = Document::open_version(&path, 1).expect("version 1");
    assert_eq!(Snapshot::of(v1.design()), expected);
    drop(v1);
    let v2 = Document::open(&path).expect("latest");
    assert_eq!(Snapshot::of(v2.design()), second);
    close(
        v2.design()
            .parameter_value(param(v2.design(), "width"))
            .unwrap(),
        5.0,
    );

    // Export to .f3d and import it back.
    let f3d = dir.join("part.f3d");
    assert!(v2.export_f3d(&f3d).expect("export"));
    let bytes = std::fs::read(&f3d).unwrap();
    let archive = cw_f3d::F3dDocument::open(&bytes).expect("valid archive");
    assert!(archive.check().is_empty(), "{:?}", archive.check());
    let imported = Document::import_f3d(&f3d).expect("import");
    assert_eq!(Snapshot::of(imported.design()), second);
    assert!(imported.is_dirty(), "an imported document is unsaved");

    // Event surface: the edits were observed in order.
    let seen = events.borrow();
    assert!(matches!(
        seen.first(),
        Some(DesignEvent::ParameterAdded { .. })
    ));
    assert!(
        seen.iter()
            .any(|e| matches!(e, DesignEvent::MarkerMoved { from: 3, to: 2 }))
    );
    assert!(
        seen.iter()
            .any(|e| matches!(e, DesignEvent::DocumentSaved { version: 1 }))
    );
    let _ = last_error();
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_cancelled_save_fails_and_leaves_the_document_dirty() {
    let dir = scratch_dir("cancel");
    let mut design = Design::new_parametric();
    feature(&mut design, FeatureClass::Extrude, &["10", "0"]);
    let events: Rc<RefCell<Vec<String>>> = Rc::default();
    let log = events.clone();
    design.subscribe_document_saving(move |n| {
        log.borrow_mut().push(format!("saving {}", n.is_save_as));
        n.is_operation_cancelled = true;
    });
    let log = events.clone();
    design.subscribe(move |e| {
        if matches!(e, DesignEvent::DocumentSaved { .. }) {
            log.borrow_mut().push("saved".into());
        }
    });
    let path = dir.join("c.c3d");
    let mut doc = Document::new(design);
    let err = doc.save_as(&path, "s").expect_err("cancelled");
    assert_eq!(err.code().value(), 3);
    assert!(!path.exists(), "a cancelled save as creates no file");
    assert!(doc.path().is_none() && doc.is_dirty());
    assert_eq!(*events.borrow(), ["saving true"]);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn undo_and_redo_walk_the_history_and_survive_a_reload() {
    let dir = scratch_dir("undo");
    let mut design = Design::new_parametric();
    let a = feature(&mut design, FeatureClass::Extrude, &["10", "0"]);
    let _b = feature(&mut design, FeatureClass::Hole, &["5", "3", "118 deg"]);
    let d1 = param(&design, "d1");
    design.set_parameter_expression(d1, "12").unwrap();
    assert_eq!(design.parameter_expression(d1).unwrap(), "12 mm");

    assert!(design.undo().unwrap());
    let d1 = param(&design, "d1");
    assert_eq!(design.parameter_expression(d1).unwrap(), "10 mm");
    assert!(design.undo().unwrap());
    assert_eq!(item_names(&design), ["Extrude1"]);
    assert!(design.redo().unwrap());
    assert_eq!(item_names(&design), ["Extrude1", "Hole1"]);
    // Handles stay valid across undo and redo: the entry keeps its index.
    assert_eq!(design.entry_name(a).unwrap(), "Extrude1");
    // Parameter names replay exactly: the hole's parameters are d3..d5 again.
    assert!(
        design
            .model_parameter_by_name(Some("d5"))
            .unwrap()
            .is_some()
    );

    let path = dir.join("u.c3d");
    let mut doc = Document::new(design);
    doc.save_as(&path, "s").unwrap();
    drop(doc);
    let mut doc = Document::open(&path).unwrap();
    // The reloaded history still undoes.
    assert!(doc.design_mut().undo().unwrap());
    assert_eq!(item_names(doc.design()), ["Extrude1"]);
    assert!(doc.is_dirty());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_tampered_snapshot_refuses_to_load() {
    let dir = scratch_dir("tamper");
    let mut design = Design::new_parametric();
    feature(&mut design, FeatureClass::Box, &[]);
    let path = dir.join("t.c3d");
    let mut doc = Document::new(design);
    doc.save_as(&path, "ok").unwrap();
    drop(doc);
    {
        let mut c = cw_c3d::Container::open(&path).unwrap();
        let head = c.head().cloned().unwrap();
        let state = c.read_section(&head, "design/state").unwrap();
        let text = String::from_utf8(state)
            .unwrap()
            .replace("BoxPrimitive1", "BoxPrimitive9");
        c.set_section("design/state", text.as_bytes()).unwrap();
        c.save("tampered").unwrap();
    }
    let err = Document::open(&path).unwrap_err();
    assert_eq!(err.code().value(), 2);
    assert_eq!(last_error().0, 2);
    // The untampered version still opens.
    assert!(Document::open_version(&path, 1).is_ok());
    let _ = std::fs::remove_dir_all(&dir);
}
