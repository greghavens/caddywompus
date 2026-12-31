use super::*;
use crate::nesting::design_source::{nest_sources, set_authoring};
use cw_design::geometry::{PrimitiveShape, SketchPlane};
use cw_design::types::translation;

/// A design of a 40 × 30 × 4 mm and a 50 × 20 × 4 mm plate, drawn on `plane`, and its nesting
/// with a study of them.
fn plates(plane: SketchPlane, flipped: bool) -> (Design, NestingAsset, PartFrames) {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    for size in [["4 cm", "3 cm", "4 mm"], ["5 cm", "2 cm", "4 mm"]] {
        let o = d.add_new_component(root, translation(7., -3., 2.)).unwrap();
        d.activate_occurrence(o).unwrap();
        d.add_primitive(PrimitiveShape::Box, plane, &size, 3)
            .unwrap();
        let c = d.occurrence_component(o).unwrap();
        let mut a = authoring(&d, c);
        a.set_flipped(flipped);
        set_authoring(&mut d, "Nest", c, &a).unwrap();
    }
    let mut asset = NestingAsset::default();
    asset.manufacture_ready = true;
    let (sources, materials) = nest_sources(&d, false);
    crate::nesting::design_source::apply(&mut asset, sources, materials);
    asset.create_study().unwrap();
    asset.studies[0].props.insert("jobQuantity".into(), 2.0);
    let frames = part_frames(&d, false);
    (d, asset, frames)
}

fn set(asset: &mut NestingAsset, name: &str, value: f64) {
    asset.studies[0].props.insert(name.into(), value);
}

fn generate(asset: &mut NestingAsset) {
    let done = asset.generate_study(0);
    assert_eq!(done.error, "");
}

#[test]
fn a_model_places_the_bodies_where_the_sheet_cuts_them() {
    for plane in [SketchPlane::XY, SketchPlane::XZ, SketchPlane::YZ] {
        for flipped in [false, true] {
            let (d, mut asset, frames) = plates(plane, flipped);
            set(&mut asset, "isAutoCreateModel", 1.0);
            generate(&mut asset);
            assert!(asset.synchronize_models(&frames, &BTreeSet::new()));
            let sheet = &asset.studies[0].nests[0].sheets[0];
            let model = asset
                .sheet_model(sheet.working_model.as_ref().unwrap())
                .unwrap();
            assert_eq!(
                model.name,
                format!("Nesting Study.1-Nest.1-{}", sheet.label)
            );
            // without stock only the parts are in the model
            assert!(model.stock.is_none() && model.sketches.is_empty());
            let geometry = model.geometry(&d);
            let shapes: Vec<Vec<NestSegment>> = serde_json::from_str(&sheet.result_file).unwrap();
            assert_eq!(geometry.bodies.len(), 4);
            for ((_, body), shape) in geometry.bodies.iter().zip(&shapes) {
                let e = body.exact_extent();
                let points: Vec<_> = shape.iter().flat_map(polyline).collect();
                let least =
                    |f: fn(&(f64, f64)) -> f64| points.iter().map(f).fold(f64::MAX, f64::min);
                let most =
                    |f: fn(&(f64, f64)) -> f64| points.iter().map(f).fold(f64::MIN, f64::max);
                for (got, want) in [
                    (e.min.x, least(|p| p.0)),
                    (e.max.x, most(|p| p.0)),
                    (e.min.y, least(|p| p.1)),
                    (e.max.y, most(|p| p.1)),
                    (e.min.z, 0.0),
                    (e.max.z, 4.0),
                ] {
                    assert!((got * 10.0 - want).abs() < 1e-6, "{got} cm, {want} mm");
                }
            }
        }
    }
}

#[test]
fn stock_is_a_body_of_the_sheets_size_with_its_remnant_cut() {
    let (d, mut asset, frames) = plates(SketchPlane::XY, false);
    set(&mut asset, "isAutoCreateModel", 1.0);
    set(&mut asset, "isIncludeStock", 1.0);
    set(&mut asset, "isShowPartOutline", 1.0);
    set(&mut asset, "requestedMinimization", 1.0);
    generate(&mut asset);
    asset.synchronize_models(&frames, &BTreeSet::new());
    let model = &asset.sheet_models[0];
    let geometry = model.geometry(&d);
    assert_eq!(geometry.bodies.len(), 5);
    let (name, body) = &geometry.bodies[0];
    let material = &asset.studies[0].nests[0].material_id;
    let kind = &asset.material(material).unwrap().material_type;
    assert_eq!(*name, format!("Stock {kind}"));
    let e = body.exact_extent();
    for (got, want) in [
        (e.min.x, 0.),
        (e.min.y, 0.),
        (e.min.z, 0.),
        (e.max.x, 100.),
        (e.max.y, 50.),
        (e.max.z, 0.4),
    ] {
        assert!((got - want).abs() < 1e-9, "{got} {want}");
    }
    // one outline per part, then the cut on the top of the sheet
    assert_eq!(model.sketches.len(), 5);
    let cut = &model.sketches[4];
    assert_eq!((cut.name.as_str(), cut.z), ("Remnant cut", 4.0));
    assert_eq!(cut.segments.len(), 1);
    assert!(geometry.sketches.iter().any(|(n, _)| n == "Remnant cut"));
}

#[test]
fn remnant_cuts_leave_the_far_side_of_the_sheet() {
    let sheet = [(0., 0.), (100., 50.)];
    let nested = [(10., 5.), (40., 30.)];
    let cut = |minimize, corner| remnant_cuts(minimize, corner, nested, sheet, 2.);
    assert!(cut(0, (false, false)).is_empty());
    assert_eq!(cut(1, (false, false)), [line((40., 50.), (40., 0.))]);
    assert_eq!(cut(1, (true, false)), [line((10., 50.), (10., 0.))]);
    assert_eq!(cut(2, (false, false)), [line((0., 30.), (100., 30.))]);
    assert_eq!(cut(2, (false, true)), [line((0., 5.), (100., 5.))]);
    assert_eq!(
        cut(3, (false, false)),
        [line((0., 30.), (40., 30.)), line((40., 30.), (40., 0.))]
    );
    // parts that reach the frame leave no remnant, and the other cut runs all the way
    let wide = [(2., 5.), (98.5, 30.)];
    assert_eq!(
        remnant_cuts(3, (false, false), wide, sheet, 2.),
        [line((0., 30.), (100., 30.))]
    );
}

#[test]
fn synchronizing_follows_the_sheets_and_keeps_models_in_use() {
    let (_, mut asset, frames) = plates(SketchPlane::XY, false);
    let none = BTreeSet::new();
    generate(&mut asset);
    // the study does not create models
    assert!(!asset.synchronize_models(&frames, &none));
    set(&mut asset, "isAutoCreateModel", 1.0);
    assert!(asset.synchronize_models(&frames, &none));
    assert!(!asset.synchronize_models(&frames, &none));
    let first = asset.sheet_models[0].id.clone();
    // the sheets of a new result get new models; the old one goes, unless a setup has it
    generate(&mut asset);
    let used = BTreeSet::from([first.clone()]);
    assert!(asset.synchronize_models(&frames, &used));
    assert_eq!(asset.sheet_models.len(), 2);
    assert!(asset.sheet_model(&first).unwrap().obsolete);
    assert!(asset.synchronize_models(&frames, &none));
    assert_eq!(asset.sheet_models.len(), 1);
    assert_ne!(asset.sheet_models[0].id, first);
    // undo gives the obsolete model back
    assert!(asset.undo());
    assert!(asset.sheet_model(&first).is_some());
}

#[test]
fn a_model_made_by_command_is_left_alone() {
    let (_, mut asset, frames) = plates(SketchPlane::XY, false);
    generate(&mut asset);
    let (id, note) = asset.create_sheet_model((0, 0, 0), &frames).unwrap();
    assert_eq!(note, None);
    assert_eq!(asset.create_sheet_model((0, 0, 0), &frames).unwrap().0, id);
    assert!(!asset.synchronize_models(&frames, &BTreeSet::new()));
    assert!(asset.create_sheet_model((0, 0, 9), &frames).is_err());
    // a part that cannot be placed is reported
    generate(&mut asset);
    let (_, note) = asset
        .create_sheet_model((0, 0, 0), &PartFrames::new())
        .unwrap();
    assert!(note.unwrap().contains("only 0 of 4 parts"));
}

#[test]
fn a_clockwise_arc_keeps_its_direction_and_extremes() {
    let arc = NestSegment::Arc {
        start: (-1., 0.),
        end: (1., 0.),
        center: (0., 0.),
        clockwise: true,
        layer: 1,
        pen: 1,
    };
    let p = polyline(&arc);
    assert_eq!((p[0], p[p.len() - 1]), ((-1., 0.), (1., 0.)));
    assert!(p.iter().any(|p| (p.1 - 1.).abs() < 1e-12));
}

#[test]
fn a_setup_can_machine_the_model_of_a_sheet() {
    use crate::document::Manufacturing;
    use crate::enums::OperationTypes;
    use crate::model::{DesignModel, EntityKind};
    let (design, mut asset, frames) = plates(SketchPlane::XY, false);
    set(&mut asset, "isAutoCreateModel", 1.0);
    set(&mut asset, "isIncludeStock", 1.0);
    generate(&mut asset);
    let mut doc = cw_design::Document::new(design);
    let mut product = Manufacturing::default();
    let (cam, model) = product.resolve(&doc).unwrap();
    let parts = model.entities_of_kind(EntityKind::BRepBody).count();
    asset.synchronize_models(&frames, &cam.sheet_models_in_use());
    let id = asset.sheet_models[0].id.clone();
    cam.nesting = asset;
    let (cam, model) = product.resolve(&doc).unwrap();
    // the design's bodies stay as they were
    assert_eq!(model.entities_of_kind(EntityKind::BRepBody).count(), parts);
    let bodies = model.sheet_model_bodies(&id).to_vec();
    assert_eq!(bodies.len(), 5);
    assert!((model.bounding_box(&bodies[0]).unwrap().max.z - 0.4).abs() < 1e-9);
    let mut input = cam.create_setup_input(OperationTypes::MillingOperation);
    input.models = bodies[1..].to_vec();
    input.set_stock_solids(bodies[..1].to_vec());
    cam.add_setup(input).unwrap();
    assert_eq!(cam.sheet_models_in_use(), BTreeSet::from([id.clone()]));
    // the model is stored with the document
    let data = product.data(&doc).unwrap().unwrap().into_owned();
    doc.set_manufacturing_data(Some(data));
    let mut reopened = Manufacturing::default();
    let (cam, model) = reopened.resolve(&doc).unwrap();
    assert_eq!(cam.nesting.sheet_models[0].id, id);
    assert_eq!(model.sheet_model_bodies(&id), bodies);
}

#[test]
fn remnant_cuts_keep_the_frame_and_corner_the_sheet_was_nested_with() {
    let (_, mut asset, frames) = plates(SketchPlane::XY, false);
    set(&mut asset, "isIncludeStock", 1.0);
    set(&mut asset, "requestedMinimization", 1.0);
    set(&mut asset, "cornerPosition", 3.0);
    generate(&mut asset);
    let cut = |asset: &mut NestingAsset| {
        let (id, _) = asset.create_sheet_model((0, 0, 0), &frames).unwrap();
        let model = asset.sheet_model(&id).unwrap().clone();
        asset.undo();
        model.sketches
    };
    let before = cut(&mut asset);
    assert_eq!(before.len(), 1);
    // a frame as wide as the rest would leave no cut, and another corner would move it
    let id = asset.studies[0].nests[0].material_id.clone();
    let material = asset.materials.iter_mut().find(|m| m.id == id).unwrap();
    material.nesting.as_mut().unwrap().frame_width = 2000.0;
    set(&mut asset, "cornerPosition", 1.0);
    assert_eq!(cut(&mut asset), before);
}
