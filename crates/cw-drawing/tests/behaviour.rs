//! End-to-end checks of drawing behaviour through the public API: sheets, view scales and
//! placement, symbols, tables, images, exports and associativity.

use cw_brep::{BRepBody, OrientedBoundingBox3D, TemporaryBRepManager};
use cw_drawing::drawing::{Drawing, SheetInput};
use cw_drawing::enums::{
    DWGFormats, DrawingStandardTypes, DrawingUnitTypes, DrawingViewStyleTypes, PDFSheetsExport,
    TangentEdgeDisplayTypes, ViewOrientationTypes, WeldDistanceTypes, WeldSymbolTypes,
};
use cw_drawing::error::ErrorCode;
use cw_drawing::export::DrawingExportOptions;
use cw_drawing::model::{ModelBody, StaticModel};
use cw_drawing::view::DrawingPoint;
use cw_math::{Point2, Point3, Vector3};

fn block(l: f64, w: f64, h: f64) -> BRepBody {
    let obb = OrientedBoundingBox3D::create(
        Point3::new(l / 2.0, w / 2.0, h / 2.0),
        Vector3::X,
        Vector3::Y,
        l,
        w,
        h,
    )
    .unwrap();
    TemporaryBRepManager::get().create_box(&obb).unwrap()
}

fn iso() -> Drawing {
    Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter)
}

fn with_view(
    scale: f64,
) -> (
    Drawing,
    cw_drawing::drawing::SheetId,
    cw_drawing::drawing::ViewId,
) {
    let mut d = iso();
    let model = StaticModel::new("P").with_body(ModelBody::new("b", "c", block(10.0, 6.0, 2.0)));
    d.set_model_reference(model.into_ref(), None);
    let s = d.active_sheet();
    let mut input = d.create_base_view_input();
    input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 150.0)));
    input.view_parameters.set_scale_value(scale).unwrap();
    let v = d.add_base_view(s, &input).unwrap();
    (d, s, v)
}

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("cw-drawing-pin-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn added_sheets_become_active_and_copies_do_not() {
    let mut d = iso();
    let first = d.active_sheet();
    let added = d.add_sheet(&SheetInput::default()).unwrap();
    assert_eq!(d.active_sheet(), added);
    d.activate_sheet(first).unwrap();
    let copy = d.copy_sheet(added, "", false).unwrap();
    assert_eq!(d.active_sheet(), first);
    d.set_sheet_name(copy, "Renamed").unwrap();
    d.copy_sheet(added, "Named", true).unwrap();
    assert_eq!(d.active_sheet(), first);
}

#[test]
fn copies_are_made_under_one_fixed_name() {
    let mut d = iso();
    let first = d.active_sheet();
    let a = d.copy_sheet(first, "", false).unwrap();
    assert_eq!(d.sheet(a).unwrap().name(), "Duplicated_Sheet");
    let e = d.copy_sheet(first, "", false).unwrap_err();
    assert_eq!(e.code(), ErrorCode::BadApiCallError);
    assert_eq!(d.sheet_count(), 2);
    d.set_sheet_name(a, "X").unwrap();
    let b = d.copy_sheet(first, "", false).unwrap();
    assert_eq!(d.sheet(b).unwrap().name(), "Duplicated_Sheet");
    // A taken name fails after the copy is made; the copy stays.
    d.set_sheet_name(b, "Y").unwrap();
    assert!(d.copy_sheet(first, "x", false).is_err());
    assert_eq!(d.sheet_count(), 4);
}

#[test]
fn deleting_the_last_sheet_leaves_a_bare_layout() {
    let (mut d, s, _) = with_view(1.0);
    assert!(d.delete_sheet(s).unwrap());
    assert_eq!(d.sheet_count(), 1);
    let fresh = d.sheet(d.active_sheet()).unwrap();
    assert_eq!(fresh.name(), "Layout1");
    assert!(fresh.content().views().is_empty());
    // Deleting the active sheet activates the next one, or the previous at the end.
    let mut d = iso();
    let a = d.active_sheet();
    let b = d.add_sheet(&SheetInput::default()).unwrap();
    let c = d.add_sheet(&SheetInput::default()).unwrap();
    d.activate_sheet(b).unwrap();
    d.delete_sheet(b).unwrap();
    assert_eq!(d.active_sheet(), c);
    d.delete_sheet(c).unwrap();
    assert_eq!(d.active_sheet(), a);
}

#[test]
fn automatic_scale_snaps_down() {
    assert_eq!(cw_drawing::view::auto_scale(10.0, 11.5, false), 1.0);
    assert_eq!(cw_drawing::view::auto_scale(40.0, 11.5, false), 0.2);
    assert_eq!(cw_drawing::view::auto_scale(40.0, 11.5, true), 0.25);
    assert_eq!(cw_drawing::view::auto_scale(10_000.0, 11.5, false), 0.00115);
    assert_eq!(cw_drawing::view::auto_scale(0.05, 11.5, false), 100.0);
    assert_eq!(cw_drawing::view::auto_scale(30.0, 7.875, true), 0.25);
}

#[test]
fn automatic_views_report_their_setting() {
    let (d, _, v) = with_view(0.0);
    assert_eq!(d.view_scale(v).unwrap(), 0.0);
    let effective = d.view_effective_scale(v).unwrap();
    assert!(effective > 0.0);
    assert_eq!(effective, d.view(v).unwrap().effective_scale());
    let (mut d, s, v) = with_view(0.0);
    d.set_view_scale(v, 0.5).unwrap();
    assert_eq!(d.view_scale(v).unwrap(), 0.5);
    d.set_view_scale(v, 0.0).unwrap();
    assert_eq!(d.view_scale(v).unwrap(), 0.0);
    // A projected child reports the parent's scale in use.
    let mut p = d.create_projected_view_input(v).unwrap();
    p.placement_point = Some(DrawingPoint::create(Point2::new(380.0, 150.0)));
    let child = d.add_projected_view(s, &p).unwrap();
    assert_eq!(
        d.view_scale(child).unwrap(),
        d.view_effective_scale(v).unwrap()
    );
}

#[test]
fn projected_views_take_their_side_from_the_placement() {
    let (mut d, s, v) = with_view(1.0);
    let at = |d: &Drawing, x: f64, y: f64| {
        let mut p = d.create_projected_view_input(v).unwrap();
        p.placement_point = Some(DrawingPoint::create(Point2::new(x, y)));
        p
    };
    // Only the exact centre of the parent is refused.
    assert!(d.add_projected_view(s, &at(&d, 200.0, 150.0)).is_err());
    // Inside the parent's box the diagonals decide: a right view, centred on the parent.
    let inside = d.add_projected_view(s, &at(&d, 205.0, 150.0)).unwrap();
    assert!((d.view(inside).unwrap().center_mm().y - 150.0).abs() < 1e-9);
    let right = d.add_projected_view(s, &at(&d, 330.0, 160.0)).unwrap();
    assert!((d.view(right).unwrap().center_mm().y - 150.0).abs() < 1e-9);
    let above = d.add_projected_view(s, &at(&d, 200.0, 260.0)).unwrap();
    assert!((d.view(above).unwrap().center_mm().x - 200.0).abs() < 1e-9);
    // A diagonal gives a view at the placement, looking from a corner.
    let diag = d.add_projected_view(s, &at(&d, 330.0, 260.0)).unwrap();
    assert_eq!(d.view(diag).unwrap().center_mm(), Point2::new(330.0, 260.0));
}

#[test]
fn shortened_tangent_edges_lose_a_twentieth_at_each_end() {
    use cw_drawing::projection::{SHORTENED_TANGENT_FRACTION, shortened_piece};
    assert_eq!(SHORTENED_TANGENT_FRACTION, 0.5 * (1.0 - 0.9));
    let (a, b) = shortened_piece(0.0, 10.0);
    assert!((a - 0.5).abs() < 1e-12 && (b - 9.5).abs() < 1e-12);
}

#[test]
fn overall_auto_dimension_gives_two_dimensions() {
    let (mut d, s, v) = with_view(1.0);
    let mut input = d.create_auto_dimension_input(s).unwrap();
    input.set_view(Some(v)).unwrap();
    d.auto_dimension(s, Some(&input)).unwrap();
    assert_eq!(d.dimension_count(s).unwrap(), 2);
}

#[test]
fn tidy_up_spacing_constants() {
    assert_eq!(cw_drawing::auto_dimension::ROW_PITCH_MM, 9.525);
    assert_eq!(cw_drawing::auto_dimension::MIN_LEADER_MM, 19.05);
}

#[test]
fn auto_break_constants() {
    use cw_drawing::auto_dimension as a;
    assert_eq!(a::MINIMUM_INDIVIDUAL_BREAK_PERCENTAGE, 10.0);
    assert_eq!(a::MINIMUM_TOTAL_BREAK_PERCENTAGE, 25.0);
    assert_eq!(a::FINAL_ASPECT_RATIO, 1.0);
    assert_eq!(a::break_gap_mm(DrawingUnitTypes::Millimeter), 6.0);
    assert!((a::break_gap_mm(DrawingUnitTypes::Inch) - 6.0).abs() < 1e-6);
}

#[test]
fn dxf_export_writes_the_active_sheet() {
    let dir = scratch("dxf");
    let (mut d, _, _) = with_view(1.0);
    d.add_sheet(&SheetInput::default()).unwrap();
    let path = dir.join("a.dxf");
    std::fs::write(&path, "old").unwrap();
    let o = d.create_dxf_export_options(path.to_str()).unwrap();
    d.execute_export(Some(&DrawingExportOptions::Dxf(o)))
        .unwrap();
    let written = std::fs::read_to_string(&path)
        .unwrap()
        .replace("\r\n", "\n");
    let pic = d.render_sheet(d.active_sheet()).unwrap();
    // The active (second, empty) sheet only: no view geometry from the first sheet.
    assert!(pic.layers.iter().all(|l| l.name != "Visible"));
    assert!(!written.contains("\nVisible\n"));
    assert!(written.contains("AC1027"));
    // The target is replaced without a backup.
    assert!(!dir.join("a.bak").exists());
    // ASME drawings are written in inches.
    let mut a = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
    let pa = dir.join("b.dxf");
    let o = a.create_dxf_export_options(pa.to_str()).unwrap();
    a.execute_export(Some(&DrawingExportOptions::Dxf(o)))
        .unwrap();
    let text = std::fs::read_to_string(&pa).unwrap().replace("\r\n", "\n");
    assert!(text.contains("$INSUNITS\n 70\n1\n"));
    assert!(text.contains("$LIMMAX\n 10\n17.0\n 20\n11.0\n"));
    let _ = &mut a;
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn image_default_size_rule() {
    use cw_drawing::image::default_image_size;
    assert_eq!(
        default_image_size(DrawingStandardTypes::Iso, 400.0, 100.0, 20.0),
        (1160.0, 290.0)
    );
    assert_eq!(
        default_image_size(DrawingStandardTypes::Iso, 400.0, 100.0, 1.0),
        (58.0, 14.5)
    );
    let (w, h) = default_image_size(DrawingStandardTypes::Asme, 100.0, 100.0, 3.0);
    assert!((w - 7.860_236_220_472_44).abs() < 1e-12 && (h - w).abs() < 1e-12);
}

#[test]
fn dwg_export_needs_a_dwg_writer() {
    let dir = scratch("dwg");
    let d = iso();
    let mut o = d
        .create_dwg_export_options(dir.join("a.dwg").to_str())
        .unwrap();
    assert_eq!(o.format(), DWGFormats::AutoCad);
    o.set_format(0).unwrap();
    let e = d
        .execute_export(Some(&DrawingExportOptions::Dwg(o)))
        .unwrap_err();
    assert_eq!(e.code(), ErrorCode::BadApiCallError);
    assert!(!dir.join("a.dwg").exists());
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn omit_keywords_match_trimmed_substrings() {
    let mut g = cw_drawing::preferences::GlobalPreferences::default();
    assert!(g.omits("hex BOLT m6"));
    assert!(g.omits("Thunderbolt"));
    assert!(!g.omits("Plate"));
    g.set_omit_components_with_keywords(" plate , pin").unwrap();
    assert!(g.omits("Base Plate"));
    assert!(g.omits("PIN 3"));
    assert!(g.omits("Spinner"));
    g.set_omit_components_with_keywords("écrou").unwrap();
    assert!(g.omits("écrou m6"));
    assert!(!g.omits("ÉCROU M6"));
}

#[test]
fn automatic_part_drawing_has_three_views() {
    use cw_drawing::creation::DrawingManager;
    use cw_drawing::datafile::DataFile;
    use cw_drawing::model::ModelRef;
    let model: ModelRef = std::sync::Arc::new(StaticModel::new("P").with_body(ModelBody::new(
        "b",
        "P",
        block(6.0, 4.0, 1.0),
    )));
    let store = move |_: &DataFile| Some(model.clone());
    let m = DrawingManager::get();
    let input = m
        .create_drawing_input(Some(&DataFile::new("p.f3d")), 0)
        .unwrap();
    let d = m.create_drawing(Some(&input), &store).unwrap().drawing;
    assert_eq!(d.sheet_count(), 1);
    assert_eq!(d.view_count(d.sheet_ids()[0]).unwrap(), 3);
}

#[test]
fn tables_hang_from_their_top_right_corner() {
    let mut d = iso();
    let s = d.active_sheet();
    let mut input = d.create_custom_table_input();
    input.row_count = 1;
    input.column_count = 1;
    let t = d.add_custom_table(s, Some(&input)).unwrap();
    assert_eq!(d.table(t).unwrap().anchor_mm(), Point2::new(410.0, 287.0));
}

#[test]
fn custom_cells_outside_the_table() {
    let mut d = iso();
    let s = d.active_sheet();
    let mut input = d.create_custom_table_input();
    input.row_count = 2;
    input.column_count = 2;
    let t = d.add_custom_table(s, Some(&input)).unwrap();
    assert_eq!(d.table_row_count(t).unwrap(), 2);
    for (r, c) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
        d.set_custom_table_cell(t, r, c, &format!("{r}{c}"))
            .unwrap();
    }
    // Past the end: accepted and nothing changes.
    assert!(d.set_custom_table_cell(t, 2, 0, "x").unwrap());
    for (r, c) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
        assert_eq!(d.custom_table_cell(t, r, c), format!("{r}{c}"));
    }
    assert_eq!(
        d.set_custom_table_cell(t, -1, 0, "x").unwrap_err().code(),
        ErrorCode::BadApiCallError
    );
    assert_eq!(d.custom_table_cell(t, 5, 5), "");
    assert_eq!(d.custom_table_cell(t, -1, 0), "");
}

#[test]
fn revision_updates_keep_empty_fields() {
    use cw_drawing::table::RevisionTableRow;
    let mut d = iso();
    let s = d.active_sheet();
    let input = d.create_revision_table_input();
    let t = d.add_revision_table(s, Some(&input)).unwrap();
    let mut row = RevisionTableRow::create();
    row.rev = "A".into();
    row.description = "First".into();
    d.add_revision(t, Some(&row)).unwrap();
    let mut update = RevisionTableRow::create();
    update.rev = "B".into();
    d.update_revision_row(t, 0, Some(&update)).unwrap();
    let rows = d.revision_table_rows(t).unwrap();
    assert_eq!(
        (rows[0].rev.as_str(), rows[0].description.as_str()),
        ("B", "First")
    );
    for e in [
        d.delete_revision_row(t, 3).unwrap_err(),
        d.update_revision_row(t, 3, Some(&update)).unwrap_err(),
        d.delete_revision_row(t, -1).unwrap_err(),
    ] {
        assert_eq!(e.code(), ErrorCode::BadApiCallError);
    }
    assert_eq!(d.revision_table_rows(t).unwrap().len(), 1);
}

#[test]
fn symbol_indices_are_positional_over_every_symbol() {
    let (mut d, s, v) = with_view(1.0);
    let curve = d.view_curve_item(v, 0).unwrap();
    let base = |d: &Drawing| {
        let mut b = cw_drawing::symbol::DrawingSymbolInput::default();
        b.set_view_curve(Some(curve)).unwrap();
        let pts = [
            Some(DrawingPoint::create(Point2::new(100.0, 100.0))),
            Some(DrawingPoint::create(Point2::new(110.0, 110.0))),
        ];
        b.set_leader_points(Some(&pts)).unwrap();
        b.set_placement_point(Some(DrawingPoint::create(Point2::new(120.0, 120.0))))
            .unwrap();
        let _ = d;
        b
    };
    let mut fcf = d.create_feature_control_frame_input();
    fcf.base = base(&d);
    d.add_feature_control_frame(s, Some(&fcf)).unwrap();
    let mut di = d.create_datum_identifier_input();
    di.base = base(&d);
    let datum = d.add_datum_identifier(s, Some(&di)).unwrap();
    assert_eq!(d.symbol_count(s), 2);
    let fcf_id = d.symbol_item(s, 0).unwrap();
    assert_eq!(
        d.symbol(fcf_id).unwrap().symbol_type(),
        cw_drawing::enums::SymbolTypes::FeatureControlFrame
    );
    assert_eq!(d.symbol_item(s, 1), Some(datum));
    assert_eq!(d.symbol_item(s, 2), None);
    assert_eq!(d.symbol_item(s, -1), None);
}

#[test]
fn asme_weld_layouts_take_two_distance_types() {
    let d = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
    let mut w = d.create_weld_symbol_input();
    w.weld
        .arrow_side()
        .set_weld_symbol_type(WeldSymbolTypes::FilletAsme)
        .unwrap();
    let o = w
        .weld
        .arrow_side()
        .type_options()
        .options(cw_drawing::weld::WeldOptionClass::FilletAsme);
    assert!(
        o.set_distance_type(WeldDistanceTypes::BetweenTwoPoints)
            .is_err()
    );
    assert!(o.set_distance_type(WeldDistanceTypes::Intermittent).is_ok());
    assert!(o.set_distance_type(WeldDistanceTypes::FromTo).is_err());
    assert_eq!(o.distance_type(), WeldDistanceTypes::Intermittent);
}

#[test]
fn selected_pdf_export_writes_every_sheet() {
    let dir = scratch("pdf");
    let mut d = iso();
    let second = d.add_sheet(&SheetInput::default()).unwrap();
    let mut o = d
        .create_pdf_export_options(dir.join("a.pdf").to_str())
        .unwrap();
    o.set_sheets_to_export(PDFSheetsExport::Selected.to_raw())
        .unwrap();
    assert_eq!(d.pdf_export_sheets(&o).unwrap(), d.sheet_ids());
    o.set_sheets_to_export(PDFSheetsExport::Current.to_raw())
        .unwrap();
    assert_eq!(d.pdf_export_sheets(&o).unwrap(), vec![second]);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn drawing_files_are_zip_archives() {
    let d = iso();
    let bytes = d
        .to_bytes(cw_drawing::persistence::FileKind::Drawing)
        .unwrap();
    assert!(bytes.starts_with(b"PK"));
}

#[test]
fn revision_zone_option_is_stored() {
    let mut d = iso();
    let s = d.active_sheet();
    let mut input = d.create_revision_table_input();
    input.do_auto_update_zone = true;
    let t = d.add_revision_table(s, Some(&input)).unwrap();
    assert!(d.revision_auto_update_zone(t).unwrap());
    d.set_revision_auto_update_zone(t, false).unwrap();
    assert!(!d.revision_auto_update_zone(t).unwrap());
}

#[test]
fn linear_direction_follows_the_placement() {
    use cw_drawing::dimension::linear_is_horizontal;
    let (a, b) = (Point2::new(0.0, 0.0), Point2::new(10.0, 10.0));
    assert!(linear_is_horizontal(a, b, Point2::new(5.0, 20.0)));
    assert!(!linear_is_horizontal(a, b, Point2::new(20.0, 5.0)));
    assert!(linear_is_horizontal(a, b, Point2::new(20.0, 20.0)));
    let (p, q) = (Point2::new(0.0, 0.0), Point2::new(4.0, 3.0));
    assert!(linear_is_horizontal(p, q, Point2::new(2.0, 10.0)));
    assert!(!linear_is_horizontal(p, q, Point2::new(10.0, 1.5)));
    for corner in [(10.0, 10.0), (-5.0, -5.0), (2.0, 1.5), (4.0, 10.0)] {
        assert!(linear_is_horizontal(p, q, Point2::new(corner.0, corner.1)));
    }
    assert!(!linear_is_horizontal(
        p,
        Point2::new(0.0, 5.0),
        Point2::new(3.0, 10.0)
    ));
}

#[test]
fn reserved_title_blocks_refuse_attributes() {
    let mut d = iso();
    let name = d.title_block_item(0).unwrap().name().to_string();
    let mut p = d.create_title_block_attribute_parameter();
    p.set_attribute_name("TITLE_1").unwrap();
    assert!(!d.set_title_block_attributes(&name, &[p.clone()]).unwrap());
    // A missing block gives false, not an error.
    assert!(!d.set_title_block_attributes("Nowhere", &[p]).unwrap());
}

#[test]
fn dimensions_follow_a_design_update() {
    /// A design whose length can be edited after it was bound to the drawing.
    #[derive(Debug)]
    struct Editable(std::sync::Mutex<(u64, f64)>);
    impl cw_drawing::model::ModelSource for Editable {
        fn name(&self) -> String {
            "P".into()
        }
        fn revision(&self) -> u64 {
            self.0.lock().unwrap().0
        }
        fn bodies(&self, _configuration: Option<&str>) -> Vec<ModelBody> {
            let l = self.0.lock().unwrap().1;
            vec![ModelBody::new("b", "c", block(l, 6.0, 2.0))]
        }
        fn property(&self, _name: &str) -> Option<String> {
            None
        }
    }
    let model = std::sync::Arc::new(Editable(std::sync::Mutex::new((1, 10.0))));
    let mut d = iso();
    d.set_model_reference(model.clone(), None);
    let s = d.active_sheet();
    let mut input = d.create_base_view_input();
    input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 150.0)));
    input.view_parameters.set_scale_value(1.0).unwrap();
    let v = d.add_base_view(s, &input).unwrap();
    let mut ad = d.create_auto_dimension_input(s).unwrap();
    ad.set_view(Some(v)).unwrap();
    d.auto_dimension(s, Some(&ad)).unwrap();
    let values = |d: &Drawing| -> Vec<f64> {
        (0..2)
            .map(|i| d.dimension_value(d.dimension_item(s, i).unwrap()).unwrap())
            .collect()
    };
    assert!(values(&d).iter().any(|x| (x - 100.0).abs() < 1e-6));
    *model.0.lock().unwrap() = (2, 12.0);
    d.update_all_references().unwrap();
    assert!(values(&d).iter().any(|x| (x - 120.0).abs() < 1e-6));
}

#[test]
fn the_view_editor_keeps_named_scales_through_a_save() {
    let (mut d, _, v) = with_view(1.0);
    // the ISO list's 1:2 is its second named scale
    assert!(d.set_view_scale_from_editor(v, 0.5, Some(1)).unwrap());
    // the same value from the same named scale is no change, from another one is
    assert!(
        !d.set_view_scale_from_editor(v, 0.5 + 5e-7, Some(1))
            .unwrap()
    );
    assert!(d.set_view_scale_from_editor(v, 0.5, None).unwrap());
    assert!(d.set_view_scale_from_editor(v, 0.5, Some(1)).unwrap());
    // a base view has no parent to follow
    assert!(!d.set_view_scale_from_editor(v, -1.0, None).unwrap());
    assert_eq!(
        cw_drawing::view_scale::view_scale_text(&d, v).unwrap(),
        "1:2"
    );
    let dir = scratch("named-scale");
    let file = dir.join("named.f2d");
    d.save(&file).unwrap();
    let (back, _) = Drawing::open(&file).unwrap();
    assert_eq!(back.view(v).unwrap().scale_id(), Some(1));
    assert_eq!(
        cw_drawing::view_scale::view_scale_text(&back, v).unwrap(),
        "1:2"
    );
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn a_reopened_drawing_keeps_its_views_through_a_scale_edit() {
    let (mut d, s, v) = with_view(1.0);
    let mut input = d.create_projected_view_input(v).unwrap();
    input.placement_point = Some(DrawingPoint::create(Point2::new(320.0, 150.0)));
    let child = d.add_projected_view(s, &input).unwrap();
    let dir = scratch("reopened-edit");
    let file = dir.join("reopened.f2d");
    d.save(&file).unwrap();
    let (mut back, _) = Drawing::open(&file).unwrap();
    let _ = std::fs::remove_dir_all(dir);
    let size = |d: &Drawing, id| {
        let (a, b) = d.view(id).unwrap().extent_mm().unwrap();
        (b.x - a.x, b.y - a.y)
    };
    let (w, h) = size(&back, v);
    let (cw, ch) = size(&back, child);
    let count = back.view(v).unwrap().curves().len();
    let center = back.view(v).unwrap().center_mm();
    // the design is not loaded: the saved geometry is drawn at the new scale
    assert!(back.set_view_scale_from_editor(v, 0.5, Some(1)).unwrap());
    assert_eq!(back.view(v).unwrap().curves().len(), count);
    let (w2, h2) = size(&back, v);
    assert!((w2 - w / 2.0).abs() < 1e-9 && (h2 - h / 2.0).abs() < 1e-9);
    assert!((back.view(v).unwrap().center_mm() - center).length() < 1e-9);
    assert_eq!(back.view_effective_scale(v).unwrap(), 0.5);
    // the projected view inherits the new scale
    let (cw2, ch2) = size(&back, child);
    assert!((cw2 - cw / 2.0).abs() < 1e-9 && (ch2 - ch / 2.0).abs() < 1e-9);
    assert_eq!(back.view_effective_scale(child).unwrap(), 0.5);
    // the saved geometry holds only the edges its style showed: the style cannot change
    let style = back.view_effective_style(v).unwrap();
    let other = if style == DrawingViewStyleTypes::VisibleEdges {
        DrawingViewStyleTypes::VisibleAndHiddenEdges
    } else {
        DrawingViewStyleTypes::VisibleEdges
    };
    assert!(back.set_view_style(v, other).is_err());
    assert_eq!(back.view_effective_style(v).unwrap(), style);
    // nor can anything else only the design can draw; a setting set to its own value passes
    let curves = back.view(v).unwrap().curves().to_vec();
    let orientation = back.view_orientation(v).unwrap();
    let turned = if orientation == ViewOrientationTypes::Top {
        ViewOrientationTypes::Front
    } else {
        ViewOrientationTypes::Top
    };
    assert!(back.set_view_orientation(v, turned).is_err());
    assert_eq!(back.view_orientation(v).unwrap(), orientation);
    assert!(back.set_view_orientation(v, orientation).is_ok());
    let tangent = back.view_tangent_edges(v).unwrap();
    let other = if tangent == TangentEdgeDisplayTypes::Off {
        TangentEdgeDisplayTypes::Shortened
    } else {
        TangentEdgeDisplayTypes::Off
    };
    assert!(back.set_view_tangent_edges(v, other).is_err());
    assert_eq!(back.view_tangent_edges(v).unwrap(), tangent);
    let mut lines = back.view_center_line_options(v).unwrap();
    lines.is_applied_to_holes = !lines.is_applied_to_holes;
    assert!(back.set_view_center_line_options(v, lines).is_err());
    assert_ne!(back.view_center_line_options(v).unwrap(), lines);
    assert_eq!(back.view(v).unwrap().curves(), curves.as_slice());
}

#[test]
fn automatic_on_a_reopened_view_is_the_scale_it_was_opened_at_whatever_came_before() {
    let (mut d, _, v) = with_view(1.0);
    let dir = scratch("automatic-after-preview");
    let file = dir.join("auto.f2d");
    d.save(&file).unwrap();
    let (mut back, _) = Drawing::open(&file).unwrap();
    let _ = std::fs::remove_dir_all(dir);
    let opened = back.view(v).unwrap().curves().to_vec();
    // an explicit preview, then Automatic: the same result as Automatic alone
    assert!(back.set_view_scale_from_editor(v, 0.5, None).unwrap());
    assert!(back.set_view_scale_from_editor(v, 0.0, None).unwrap());
    assert_eq!(back.view_effective_scale(v).unwrap(), 1.0);
    assert_eq!(back.view(v).unwrap().curves(), opened.as_slice());
    // a preview so small it lies within the editor's tolerance of 0 does not hide Automatic
    assert!(back.set_view_scale_from_editor(v, 1e-7, None).unwrap());
    assert!(back.set_view_scale_from_editor(v, 0.0, None).unwrap());
    assert_eq!(back.view(v).unwrap().scale_setting(), 0.0);
    assert_eq!(back.view_effective_scale(v).unwrap(), 1.0);
    // Automatic on a view already automatic changes nothing
    assert!(!back.set_view_scale_from_editor(v, 0.0, None).unwrap());
}

#[test]
fn a_reopened_view_is_drawn_again_from_its_geometry_as_opened() {
    let (mut d, _, v) = with_view(1.0);
    let dir = scratch("tiny-preview");
    let file = dir.join("tiny.f2d");
    d.save(&file).unwrap();
    let (mut back, _) = Drawing::open(&file).unwrap();
    let _ = std::fs::remove_dir_all(dir);
    let opened = back.view(v).unwrap().curves().to_vec();
    // a preview so small its coordinates round onto the view's center, then 1:1 again
    assert!(back.set_view_scale_from_editor(v, 1e-20, None).unwrap());
    assert!(back.set_view_scale_from_editor(v, 1.0, None).unwrap());
    assert_eq!(back.view(v).unwrap().curves(), opened.as_slice());
    assert!(back.set_view_scale_from_editor(v, 0.5, None).unwrap());
    assert!(back.set_view_scale_from_editor(v, 1.0, None).unwrap());
    assert_eq!(back.view(v).unwrap().curves(), opened.as_slice());
    // a view moved between scale changes stays where it was moved
    let extent = |d: &Drawing| d.view(v).unwrap().extent_mm().unwrap();
    let (lo, hi) = extent(&back);
    let center = back.view(v).unwrap().center_mm();
    assert!(back.set_view_scale_from_editor(v, 0.5, None).unwrap());
    let delta = cw_math::Vector2::new(40.0, -25.0);
    back.move_view_by(v, delta).unwrap();
    assert!(back.set_view_scale_from_editor(v, 1.0, None).unwrap());
    let (lo2, hi2) = extent(&back);
    assert!(((lo2 - lo) - delta).length() < 1e-9 && ((hi2 - hi) - delta).length() < 1e-9);
    assert!((back.view(v).unwrap().center_mm() - (center + delta)).length() < 1e-9);
}

#[test]
fn a_scale_that_is_no_number_is_never_stored() {
    let (mut d, _, v) = with_view(1.0);
    for model in [None, Some(StaticModel::new("empty").into_ref())] {
        if let Some(m) = model {
            // a design with no bodies draws nothing, so no geometry check is reached
            d.set_model_reference(m, None);
        }
        let setting = d.view(v).unwrap().scale_setting();
        assert!(
            d.set_view_scale_from_editor(v, f64::INFINITY, None)
                .is_err()
        );
        assert!(d.set_view_scale(v, f64::INFINITY).is_err());
        assert_eq!(d.view(v).unwrap().scale_setting(), setting);
        let dir = scratch("no-number");
        let file = dir.join("scale.f2d");
        d.save(&file).unwrap();
        assert!(Drawing::open(&file).is_ok());
        let _ = std::fs::remove_dir_all(dir);
    }
}

#[test]
fn a_scale_too_large_to_draw_leaves_the_drawing_as_it_was() {
    let (mut d, s, v) = with_view(1.0);
    let mut input = d.create_projected_view_input(v).unwrap();
    input.placement_point = Some(DrawingPoint::create(Point2::new(320.0, 150.0)));
    let child = d.add_projected_view(s, &input).unwrap();
    let before = d.clone();
    // finite, but the projection overflows: nothing changes and the drawing still saves
    assert!(d.set_view_scale(v, 1e308).is_err());
    assert!(d.set_view_scale_from_editor(v, 1e308, None).is_err());
    let same = |a: &Drawing, b: &Drawing| {
        [v, child].iter().all(|&id| {
            let (x, y) = (a.view(id).unwrap(), b.view(id).unwrap());
            x.curves() == y.curves() && x.scale_setting() == y.scale_setting()
        }) && a.view_effective_scale(v).unwrap() == b.view_effective_scale(v).unwrap()
    };
    assert!(same(&d, &before));
    let dir = scratch("too-large");
    let file = dir.join("large.f2d");
    d.save(&file).unwrap();
    let (mut back, _) = Drawing::open(&file).unwrap();
    let _ = std::fs::remove_dir_all(dir);
    assert_eq!(back.view(v).unwrap().curves(), d.view(v).unwrap().curves());
    // reopened without the design: the saved geometry cannot grow that far either
    let kept = back.clone();
    assert!(back.set_view_scale_from_editor(v, 1e308, None).is_err());
    assert!(same(&back, &kept));
}

#[test]
fn choosing_the_parents_named_scale_again_changes_nothing() {
    let (mut d, s, v) = with_view(1.0);
    let mut input = d.create_projected_view_input(v).unwrap();
    input.placement_point = Some(DrawingPoint::create(Point2::new(320.0, 150.0)));
    let child = d.add_projected_view(s, &input).unwrap();
    // the parent at the ISO list's 1:2, the child at a scale of its own
    assert!(d.set_view_scale_from_editor(v, 0.5, Some(1)).unwrap());
    assert!(d.set_view_scale_from_editor(child, 0.25, None).unwrap());
    let parent_entry = |d: &Drawing| {
        cw_drawing::view_scale::read_editor_scale(d, child, "1:2 (From parent)")
            .unwrap()
            .unwrap()
    };
    let (value, named) = parent_entry(&d);
    assert_eq!((value, named), (-1.0, Some(1)));
    assert!(d.set_view_scale_from_editor(child, value, named).unwrap());
    assert_eq!(d.view(child).unwrap().scale_id(), Some(1));
    assert_eq!(d.view_effective_scale(child).unwrap(), 0.5);
    // the same entry again is no change
    let (value, named) = parent_entry(&d);
    assert!(!d.set_view_scale_from_editor(child, value, named).unwrap());
}
