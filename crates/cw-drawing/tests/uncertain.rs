//! Pins of the behaviour chosen for open specification questions (see the
//! `cw_drawing::uncertain` module). Run with `--ignored`.

use cw_brep::{BRepBody, OrientedBoundingBox3D, TemporaryBRepManager};
use cw_drawing::drawing::{Drawing, SheetInput};
use cw_drawing::enums::{
    DWGFormats, DrawingStandardTypes, DrawingUnitTypes, PDFSheetsExport, WeldDistanceTypes,
    WeldSymbolTypes,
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
#[ignore = "needs differential confirmation"]
fn new_and_copied_sheets_become_active() {
    let mut d = iso();
    let first = d.active_sheet();
    let added = d.add_sheet(&SheetInput::default()).unwrap();
    assert_eq!(d.active_sheet(), added);
    let copy = d.copy_sheet(first, "", false).unwrap();
    assert_eq!(d.active_sheet(), copy);
}

#[test]
#[ignore = "needs differential confirmation"]
fn copies_are_named_copy_then_counted() {
    let mut d = iso();
    let first = d.active_sheet();
    let a = d.copy_sheet(first, "", false).unwrap();
    let b = d.copy_sheet(first, "", false).unwrap();
    assert_eq!(d.sheet(a).unwrap().name(), "Sheet1 Copy");
    assert_eq!(d.sheet(b).unwrap().name(), "Sheet1 Copy (2)");
}

#[test]
#[ignore = "needs differential confirmation"]
fn deleting_the_last_sheet_leaves_a_blank_sheet() {
    let mut d = iso();
    let only = d.active_sheet();
    assert!(d.delete_sheet(only).unwrap());
    assert_eq!(d.sheet_count(), 1);
    assert_eq!(d.sheet(d.active_sheet()).unwrap().name(), "Sheet1");
}

#[test]
#[ignore = "needs differential confirmation"]
fn automatic_scale_snaps_down() {
    assert_eq!(cw_drawing::view::auto_scale(10.0, 11.5, false), 1.0);
    assert_eq!(cw_drawing::view::auto_scale(40.0, 11.5, false), 0.2);
    assert_eq!(cw_drawing::view::auto_scale(40.0, 11.5, true), 0.25);
}

#[test]
#[ignore = "needs differential confirmation"]
fn automatic_views_report_their_setting() {
    let (d, _, v) = with_view(0.0);
    assert_eq!(d.view_scale(v).unwrap(), 0.0);
    let effective = d.view_effective_scale(v).unwrap();
    assert!(effective > 0.0);
    assert_eq!(effective, d.view(v).unwrap().effective_scale());
}

#[test]
#[ignore = "needs differential confirmation"]
fn projected_views_must_lie_outside_the_parent() {
    let (mut d, s, v) = with_view(1.0);
    let mut p = d.create_projected_view_input(v).unwrap();
    p.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 150.0)));
    assert!(d.add_projected_view(s, &p).is_err());
    p.placement_point = Some(DrawingPoint::create(Point2::new(330.0, 150.0)));
    assert!(d.add_projected_view(s, &p).is_ok());
}

#[test]
#[ignore = "needs differential confirmation"]
fn shortened_tangent_edges_lose_five_percent() {
    assert_eq!(cw_drawing::projection::SHORTENED_TANGENT_FRACTION, 0.05);
}

#[test]
#[ignore = "needs differential confirmation"]
fn overall_auto_dimension_gives_two_dimensions() {
    let (mut d, s, v) = with_view(1.0);
    let mut input = d.create_auto_dimension_input(s).unwrap();
    input.set_view(Some(v)).unwrap();
    d.auto_dimension(s, Some(&input)).unwrap();
    assert_eq!(d.dimension_count(s).unwrap(), 2);
}

#[test]
#[ignore = "needs differential confirmation"]
fn tidy_up_spacing_constants() {
    assert_eq!(cw_drawing::auto_dimension::ROW_PITCH_MM, 9.525);
    assert_eq!(cw_drawing::auto_dimension::MIN_LEADER_MM, 19.05);
}

#[test]
#[ignore = "needs differential confirmation"]
fn auto_break_constants() {
    use cw_drawing::auto_dimension as a;
    assert_eq!(a::MINIMUM_INDIVIDUAL_BREAK_PERCENTAGE, 10.0);
    assert_eq!(a::MINIMUM_TOTAL_BREAK_PERCENTAGE, 25.0);
    assert_eq!(a::FINAL_ASPECT_RATIO, 1.0);
    assert_eq!(a::break_gap_mm(DrawingStandardTypes::Iso), 6.0);
}

#[test]
#[ignore = "needs differential confirmation"]
fn dxf_export_writes_the_active_sheet() {
    let dir = scratch("dxf");
    let (mut d, _, _) = with_view(1.0);
    d.add_sheet(&SheetInput::default()).unwrap();
    let path = dir.join("a.dxf");
    let o = d.create_dxf_export_options(path.to_str()).unwrap();
    d.execute_export(Some(&DrawingExportOptions::Dxf(o)))
        .unwrap();
    let written = std::fs::read_to_string(&path).unwrap();
    let pic = d.render_sheet(d.active_sheet()).unwrap();
    assert_eq!(
        written,
        cw_drawing::dxf::write_dxf(&pic, &cw_drawing::dxf::DxfOptions::default())
    );
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
#[ignore = "needs differential confirmation"]
fn image_default_size_rule() {
    use cw_drawing::image::default_image_size;
    assert_eq!(
        default_image_size(DrawingStandardTypes::Iso, 400.0, 100.0, 20.0),
        (20.0, 5.0)
    );
    let (w, h) = default_image_size(DrawingStandardTypes::Asme, 100.0, 100.0, 3.0);
    assert!((h - 3.0 / 1.498).abs() < 1e-12 && (w - h).abs() < 1e-12);
}

#[test]
#[ignore = "needs differential confirmation"]
fn dwg_export_is_not_implemented_here() {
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
    assert_eq!(e.code(), ErrorCode::OperationFailed);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
#[ignore = "needs differential confirmation"]
fn omit_keywords_match_trimmed_substrings() {
    let mut g = cw_drawing::preferences::GlobalPreferences::default();
    assert!(g.omits("hex BOLT m6"));
    assert!(!g.omits("Plate"));
    g.set_omit_components_with_keywords(" plate , pin").unwrap();
    assert!(g.omits("Base Plate"));
    assert!(g.omits("PIN 3"));
}

#[test]
#[ignore = "needs differential confirmation"]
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
#[ignore = "needs differential confirmation"]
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
#[ignore = "needs differential confirmation"]
fn custom_cells_outside_the_table() {
    let mut d = iso();
    let s = d.active_sheet();
    let mut input = d.create_custom_table_input();
    input.row_count = 2;
    input.column_count = 2;
    let t = d.add_custom_table(s, Some(&input)).unwrap();
    assert_eq!(d.table_row_count(t).unwrap(), 2);
    assert!(d.set_custom_table_cell(t, 2, 0, "x").is_err());
    assert_eq!(d.custom_table_cell(t, 5, 5), "");
}

#[test]
#[ignore = "needs differential confirmation"]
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
    assert!(d.delete_revision_row(t, 3).is_err());
}

#[test]
#[ignore = "needs differential confirmation"]
fn symbol_indices_resolve_datum_identifiers() {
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
    assert_eq!(d.symbol_item(s, 0), Some(datum));
    assert_eq!(d.symbol_item(s, 1), None);
}

#[test]
#[ignore = "needs differential confirmation"]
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
}

#[test]
#[ignore = "needs differential confirmation"]
fn selected_pdf_export_is_the_active_sheet() {
    let dir = scratch("pdf");
    let mut d = iso();
    let second = d.add_sheet(&SheetInput::default()).unwrap();
    let mut o = d
        .create_pdf_export_options(dir.join("a.pdf").to_str())
        .unwrap();
    o.set_sheets_to_export(PDFSheetsExport::Selected.to_raw())
        .unwrap();
    assert_eq!(d.pdf_export_sheets(&o).unwrap(), vec![second]);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
#[ignore = "needs differential confirmation"]
fn drawing_files_are_zip_archives() {
    let d = iso();
    let bytes = d
        .to_bytes(cw_drawing::persistence::FileKind::Drawing)
        .unwrap();
    assert!(bytes.starts_with(b"PK"));
}

#[test]
#[ignore = "needs differential confirmation"]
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
#[ignore = "needs differential confirmation"]
fn linear_direction_follows_the_placement() {
    use cw_drawing::dimension::linear_is_horizontal;
    let (a, b) = (Point2::new(0.0, 0.0), Point2::new(10.0, 10.0));
    assert!(linear_is_horizontal(a, b, Point2::new(5.0, 20.0)));
    assert!(!linear_is_horizontal(a, b, Point2::new(20.0, 5.0)));
    assert!(linear_is_horizontal(a, b, Point2::new(20.0, 20.0)));
}

#[test]
#[ignore = "needs differential confirmation"]
fn reserved_title_blocks_refuse_attributes() {
    let mut d = iso();
    let name = d.title_block_item(0).unwrap().name().to_string();
    let mut p = d.create_title_block_attribute_parameter();
    p.set_attribute_name("TITLE_1").unwrap();
    assert!(!d.set_title_block_attributes(&name, &[p]).unwrap());
}

#[test]
#[ignore = "needs differential confirmation"]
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
