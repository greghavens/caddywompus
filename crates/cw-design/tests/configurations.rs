//! Configured designs: the top table, rows, columns, cells, activation and custom theme
//! tables (design-structure.md §17).

mod common;

use common::feature;
use cw_design::configurations::api::ColumnKind;
use cw_design::configurations::table::{PropertyKind, TableKind};
use cw_design::types::{Entity, ValueInput};
use cw_design::{Design, DesignResult};
use cw_features::FeatureClass;

fn code<T: std::fmt::Debug>(r: DesignResult<T>) -> i32 {
    r.expect_err("the call should fail").code().value()
}

fn expr(s: &str) -> ValueInput {
    ValueInput::Expression(s.into())
}

#[test]
fn creating_the_table_gives_one_row_and_the_part_number_column() {
    let mut d = Design::new_parametric();
    let p = d
        .add_user_parameter("len", &expr("10 mm"), "mm", "")
        .unwrap();
    assert!(d.configuration_top_table().is_none());
    let top = d.create_configured_design().unwrap();
    assert_eq!(d.configuration_top_table(), Some(top.clone()));
    assert_eq!(d.config_table_name(&top).unwrap(), "Configurations");
    assert_eq!(d.config_table_id(&top).unwrap(), "1");
    let rows = d.config_rows(&top).unwrap();
    assert_eq!(rows.len(), 1);
    assert_eq!(d.config_row_name(&rows[0]).unwrap(), "Configuration 1");
    assert_eq!(d.config_active_row().unwrap(), rows[0]);
    assert!(d.config_test_row().unwrap().is_none());
    let cols = d.config_columns(&top).unwrap();
    assert_eq!(cols.len(), 1);
    assert_eq!(d.config_column_title(&cols[0]).unwrap(), "Part Number");
    // The first row's part number is generated and pushed to the root component.
    let pn = d
        .config_cell_property(&d.config_row_cell(&rows[0], 0).unwrap())
        .unwrap();
    assert_eq!(pn.len(), 23);
    let root = d.root_component_key();
    assert_eq!(d.component_part_number(root).unwrap(), pn);
    // Only the default property column: not configured yet.
    assert!(!d.is_configured_design());
    // A second call returns the same table.
    assert_eq!(d.create_configured_design().unwrap(), top);
    // Ids are 36-character lower-case UUIDs.
    let id = d.config_row_id(&rows[0]).unwrap();
    assert_eq!(id.len(), 36);
    assert_eq!(id, id.to_lowercase());
    // A parameter column makes the design configured.
    let col = d.add_config_parameter_column(&top, p).unwrap();
    assert!(d.is_configured_design());
    assert_eq!(d.config_column_title(&col).unwrap(), "len");
    // Adding it again returns the same column.
    assert_eq!(d.add_config_parameter_column(&top, p).unwrap(), col);
    // Creating the table cannot be undone; the column add can.
    assert!(!d.undo_labels().contains(&"configure design".to_owned()));
    assert!(d.undo().unwrap());
    assert!(!d.is_configured_design());
    assert!(d.configuration_top_table().is_some());
}

#[test]
fn rows_copy_the_active_row_and_activation_drives_the_model() {
    let mut d = Design::new_parametric();
    let p = d
        .add_user_parameter("len", &expr("10 mm"), "mm", "")
        .unwrap();
    let top = d.create_configured_design().unwrap();
    let col = d.add_config_parameter_column(&top, p).unwrap();
    let r1 = d.config_row_item(&top, 0).unwrap();
    let r2 = d.add_config_row(&top, "").unwrap();
    assert_eq!(d.config_row_name(&r2).unwrap(), "Configuration 2");
    // The new row is active and copies the active row's values.
    assert_eq!(d.config_active_row().unwrap(), r2);
    let c2 = d
        .config_row_cell_by_id(&r2, &d.config_column_id(&col).unwrap())
        .unwrap()
        .unwrap();
    assert_eq!(d.config_cell_expression(&c2).unwrap(), "10 mm");
    // Each top row has its own part number.
    let pn = |d: &Design, r| {
        d.config_cell_property(&d.config_row_cell(r, 0).unwrap())
            .unwrap()
    };
    assert_ne!(pn(&d, &r1), pn(&d, &r2));
    // Editing the active row's cell changes the model at once.
    d.set_config_cell_expression(&c2, "20 mm").unwrap();
    assert!((d.parameter_value(p).unwrap() - 2.0).abs() < 1e-9);
    // Editing another row's cell does not.
    let c1 = d.config_row_cell(&r1, 1).unwrap();
    d.set_config_cell_value(&c1, 3.0).unwrap();
    assert!((d.parameter_value(p).unwrap() - 2.0).abs() < 1e-9);
    assert!((d.config_cell_value(&c1).unwrap() - 3.0).abs() < 1e-9);
    // Activating row 1 applies its values; one undo goes back to row 2.
    assert!(d.activate_config_row(&r1).unwrap());
    assert_eq!(d.config_active_row().unwrap(), r1);
    assert!((d.parameter_value(p).unwrap() - 3.0).abs() < 1e-9);
    let root = d.root_component_key();
    assert_eq!(d.component_part_number(root).unwrap(), pn(&d, &r1));
    assert!(d.activate_config_row(&r1).unwrap());
    d.undo().unwrap();
    assert_eq!(d.config_active_row().unwrap(), r2);
    assert!((d.parameter_value(p).unwrap() - 2.0).abs() < 1e-9);
    // A direct model edit is echoed into the active row only.
    d.set_parameter_expression(p, "7 mm").unwrap();
    assert_eq!(d.config_cell_expression(&c2).unwrap(), "7 mm");
    assert!((d.config_cell_value(&c1).unwrap() - 3.0).abs() < 1e-9);
    // Cell validation.
    assert_eq!(code(d.set_config_cell_expression(&c2, "")), 3);
    assert_eq!(code(d.set_config_cell_expression(&c2, "3 kg")), 3);
    assert_eq!(code(d.set_config_cell_text_value(&c2, "x")), 3);
    assert_eq!(code(d.config_cell_text_value(&c2)), 2);
    assert_eq!(code(d.config_cell_is_suppressed(&c2)), 3);
}

#[test]
fn row_names_follow_the_rules() {
    let mut d = Design::new_parametric();
    let top = d.create_configured_design().unwrap();
    let r1 = d.config_row_item(&top, 0).unwrap();
    let small = d.add_config_row(&top, "Small").unwrap();
    // An existing name returns that row and creates nothing.
    assert_eq!(d.add_config_row(&top, "Small").unwrap(), small);
    assert_eq!(d.config_rows(&top).unwrap().len(), 2);
    // The default name counts rows and deletions.
    // Two rows and no deletions: the first candidate is 2.
    let r3 = d.add_config_row(&top, "").unwrap();
    assert_eq!(d.config_row_name(&r3).unwrap(), "Configuration 2");
    // A copy goes right after its source, is not activated and takes a counter.
    let active = d.config_active_row().unwrap();
    let copy = d.copy_config_row(&small, "").unwrap();
    assert_eq!(d.config_row_name(&copy).unwrap(), "Small (1)");
    assert_eq!(d.config_row_index(&copy).unwrap(), 2);
    assert_eq!(d.config_active_row().unwrap(), active);
    let copy2 = d.copy_config_row(&small, "Small (1)").unwrap();
    assert_eq!(d.config_row_name(&copy2).unwrap(), "Small (1) (1)");
    // Renaming: reserved characters and blanks fail, duplicates take a counter.
    assert_eq!(code(d.set_config_row_name(&r3, "a/b")), 3);
    assert_eq!(code(d.set_config_row_name(&r3, "  ")), 3);
    d.set_config_row_name(&r3, "Small").unwrap();
    assert_eq!(d.config_row_name(&r3).unwrap(), "Small (2)");
    // Lookups.
    assert_eq!(code(d.config_row_by_name(&top, "")), 3);
    assert_eq!(
        d.config_row_by_name(&top, "Small").unwrap(),
        Some(small.clone())
    );
    assert_eq!(code(d.config_row_item(&top, 99)), 3);
    // The first row cannot be deleted.
    assert_eq!(code(d.delete_config_row(&r1)), 3);
    // Deleting the active row activates the next row below, else the one above.
    d.activate_config_row(&small).unwrap();
    d.delete_config_row(&small).unwrap();
    assert_eq!(d.config_active_row().unwrap(), copy2);
    assert_eq!(code(d.config_row_name(&small)), 4);
    let last = d.config_rows(&top).unwrap().last().cloned().unwrap();
    d.activate_config_row(&last).unwrap();
    d.delete_config_row(&last).unwrap();
    let rows = d.config_rows(&top).unwrap();
    assert_eq!(d.config_active_row().unwrap(), rows[rows.len() - 1]);
    // Three rows and two deletions: numbering starts at 5.
    let r = d.add_config_row(&top, "").unwrap();
    assert_eq!(d.config_row_name(&r).unwrap(), "Configuration 5");
}

#[test]
fn suppression_and_visibility_columns() {
    let mut d = Design::new_parametric();
    let f = feature(&mut d, FeatureClass::Extrude, &["1", "0"]);
    let s = d.add_sketch(None).unwrap();
    let top = d.create_configured_design().unwrap();
    // A sketch cannot be suppressed by a configuration but its visibility can.
    assert_eq!(
        code(d.add_config_suppress_column(&top, Entity::Feature(s))),
        3
    );
    let vis = d
        .add_config_visibility_column(&top, Entity::Feature(s))
        .unwrap();
    let sup = d
        .add_config_suppress_column(&top, Entity::Feature(f))
        .unwrap();
    assert_eq!(
        d.config_column_title(&sup).unwrap(),
        d.entry_name(f).unwrap()
    );
    let r1 = d.config_row_item(&top, 0).unwrap();
    let r2 = d.add_config_row(&top, "").unwrap();
    let sc = d
        .config_row_cell_by_id(&r2, &d.config_column_id(&sup).unwrap())
        .unwrap()
        .unwrap();
    let vc = d
        .config_row_cell_by_id(&r2, &d.config_column_id(&vis).unwrap())
        .unwrap()
        .unwrap();
    assert!(!d.config_cell_is_suppressed(&sc).unwrap());
    assert!(d.config_cell_is_visible(&vc).unwrap());
    d.set_config_cell_is_suppressed(&sc, true).unwrap();
    d.set_config_cell_is_visible(&vc, false).unwrap();
    assert!(d.is_suppressed(f).unwrap());
    assert!(!d.is_light_bulb_on(Entity::Feature(s)).unwrap());
    d.activate_config_row(&r1).unwrap();
    assert!(!d.is_suppressed(f).unwrap());
    assert!(d.is_light_bulb_on(Entity::Feature(s)).unwrap());
    // A direct suppression is echoed into the active row.
    d.set_suppressed(&[Entity::Feature(f)], true).unwrap();
    let c1 = d
        .config_row_cell_by_id(&r1, &d.config_column_id(&sup).unwrap())
        .unwrap()
        .unwrap();
    assert!(d.config_cell_is_suppressed(&c1).unwrap());
}

#[test]
fn property_columns_and_titles() {
    let mut d = Design::new_parametric();
    let p = d
        .add_user_parameter("len", &expr("10 mm"), "mm", "")
        .unwrap();
    let top = d.create_configured_design().unwrap();
    let pn = d.config_column_item(&top, 0).unwrap();
    assert_eq!(code(d.delete_config_column(&pn)), 2);
    assert_eq!(code(d.set_config_column_title(&pn, "X")), 3);
    let root = d.root_component_key();
    assert_eq!(
        code(d.add_config_property_column(&top, root, PropertyKind::PartNumber)),
        3
    );
    // Editing the default property column makes the design configured.
    let r1 = d.config_row_item(&top, 0).unwrap();
    d.set_config_cell_property(&d.config_row_cell(&r1, 0).unwrap(), "PN-1")
        .unwrap();
    assert_eq!(d.component_part_number(root).unwrap(), "PN-1");
    assert!(d.is_configured_design());
    // A parameter column's title is the parameter's name.
    let col = d.add_config_parameter_column(&top, p).unwrap();
    assert_eq!(code(d.set_config_column_title(&col, "")), 3);
    d.set_config_column_title(&col, "width").unwrap();
    assert_eq!(d.parameter_name(p).unwrap(), "width");
    assert_eq!(d.config_column_title(&col).unwrap(), "width");
    assert_eq!(d.config_column_index(&col).unwrap(), 1);
    assert_eq!(code(d.config_table_cell(&top, 5, 0)), 3);
    d.delete_config_column(&col).unwrap();
    assert_eq!(code(d.config_column_title(&col)), 4);

    // Another component's description is configurable, and the active row's cell
    // drives it.
    let occ = d
        .add_new_component(root, cw_design::types::translation(0.0, 0.0, 0.0))
        .unwrap();
    let comp = d
        .occurrence_component(cw_design::types::OccurrencePath::from(occ))
        .unwrap();
    let desc = d
        .add_config_property_column(&top, comp, PropertyKind::Description)
        .unwrap();
    let cell = d
        .config_row_cell_by_id(&r1, &d.config_column_id(&desc).unwrap())
        .unwrap()
        .unwrap();
    d.set_config_cell_property(&cell, "bracket").unwrap();
    assert_eq!(d.component_description(comp).unwrap(), "bracket");
    assert_eq!(code(d.delete_config_column(&desc)), 2);
}

#[test]
fn custom_theme_tables_group_and_return_columns() {
    let mut d = Design::new_parametric();
    let a = d.add_user_parameter("a", &expr("1 mm"), "mm", "").unwrap();
    let b = d.add_user_parameter("b", &expr("1 mm"), "mm", "").unwrap();
    let top = d.create_configured_design().unwrap();
    let ca = d.add_config_parameter_column(&top, a).unwrap();
    let cb = d.add_config_parameter_column(&top, b).unwrap();
    let r1 = d.config_row_item(&top, 0).unwrap();
    let r2 = d.add_config_row(&top, "").unwrap();
    let r3 = d.add_config_row(&top, "").unwrap();
    let cell = |d: &Design, r, c: &cw_design::configurations::api::ConfigColumnKey| {
        d.config_row_cell_by_id(r, &d.config_column_id(c).unwrap())
            .unwrap()
            .unwrap()
    };
    d.set_config_cell_expression(&cell(&d, &r2, &ca), "2 mm")
        .unwrap();
    // Invalid theme inputs.
    assert_eq!(code(d.add_custom_theme_table(&[])), 3);
    assert_eq!(code(d.add_custom_theme_table(&[ca.clone(), ca.clone()])), 3);
    let pn = d.config_column_item(&top, 0).unwrap();
    assert_eq!(code(d.add_custom_theme_table(&[pn])), 5);
    // Rows 1 and 3 share a = 1 mm; row 2 has 2 mm: two theme rows.
    let theme = d.add_custom_theme_table(std::slice::from_ref(&ca)).unwrap();
    assert_eq!(d.config_table_name(&theme).unwrap(), "Theme Table 1");
    // A theme table's own name counts as taken.
    assert_eq!(
        code(d.set_custom_theme_table_name(&theme, "Theme Table 1")),
        3
    );
    assert_eq!(d.config_table_kind(&theme).unwrap(), TableKind::CustomTheme);
    let names: Vec<String> = d
        .config_rows(&theme)
        .unwrap()
        .iter()
        .map(|r| d.config_row_name(r).unwrap())
        .collect();
    assert_eq!(names, ["Theme 1", "Theme 2"]);
    // The moved column's old handle is gone; the theme column took its place.
    assert_eq!(code(d.config_column_title(&ca)), 4);
    let tc = d.config_column_item(&top, 1).unwrap();
    assert_eq!(d.config_column_title(&tc).unwrap(), "Theme Table 1");
    assert_eq!(d.config_column_referenced_table(&tc).unwrap(), theme);
    let tc3 = d.config_row_cell(&r3, 1).unwrap();
    let theme_rows = d.config_rows(&theme).unwrap();
    assert_eq!(d.config_cell_theme_row(&tc3).unwrap(), theme_rows[0]);
    // Theme rows cannot be activated; pointing row 3 at theme row 2 drives the model.
    assert_eq!(code(d.activate_config_row(&theme_rows[1])), 3);
    d.set_config_cell_theme_row(&tc3, &theme_rows[1]).unwrap();
    assert!((d.parameter_value(a).unwrap() - 0.2).abs() < 1e-9);
    assert_eq!(code(d.set_config_cell_theme_row(&tc3, &r1)), 3);
    // Renaming the theme renames its column.
    d.set_config_column_title(&tc, "Sizes").unwrap();
    assert_eq!(d.config_table_name(&theme).unwrap(), "Sizes");
    // Move b into the theme: rows split where b differs within a theme row.
    d.set_config_cell_expression(&cell(&d, &r1, &cb), "5 mm")
        .unwrap();
    d.set_config_cell_expression(&cell(&d, &r3, &cb), "9 mm")
        .unwrap();
    let moved = d
        .move_config_columns(&top, std::slice::from_ref(&cb), &theme)
        .unwrap();
    assert_eq!(code(d.config_column_title(&cb)), 4);
    assert_eq!(d.config_column_table(&moved[0]).unwrap(), theme);
    assert_eq!(d.config_rows(&theme).unwrap().len(), 3);
    // Deleting the theme with its columns kept moves them back with each row's values.
    d.delete_custom_theme_table(&theme, false).unwrap();
    assert_eq!(code(d.config_table_name(&theme)), 4);
    let titles: Vec<String> = d
        .config_columns(&top)
        .unwrap()
        .iter()
        .map(|c| d.config_column_title(c).unwrap())
        .collect();
    assert_eq!(titles, ["Part Number", "a", "b"]);
    let value = |d: &Design, r, col: usize| {
        d.config_cell_value(&d.config_row_cell(r, col).unwrap())
            .unwrap()
    };
    assert!((value(&d, &r1, 1) - 0.1).abs() < 1e-9);
    assert!((value(&d, &r2, 1) - 0.2).abs() < 1e-9);
    assert!((value(&d, &r3, 1) - 0.2).abs() < 1e-9);
    assert!((value(&d, &r1, 2) - 0.5).abs() < 1e-9);
    assert!((value(&d, &r2, 2) - 0.1).abs() < 1e-9);
    assert!((value(&d, &r3, 2) - 0.9).abs() < 1e-9);
}

#[test]
fn the_table_survives_save_and_reopen() {
    let mut d = Design::new_parametric();
    let p = d
        .add_user_parameter("len", &expr("10 mm"), "mm", "")
        .unwrap();
    let top = d.create_configured_design().unwrap();
    d.add_config_parameter_column(&top, p).unwrap();
    let r2 = d.add_config_row(&top, "Big").unwrap();
    let c = d.config_row_cell(&r2, 1).unwrap();
    d.set_config_cell_expression(&c, "30 mm").unwrap();
    let reopened = Design::from_history(*d.seed(), d.history().to_vec()).unwrap();
    let top2 = reopened.configuration_top_table().unwrap();
    let rows = reopened.config_rows(&top2).unwrap();
    assert_eq!(rows.len(), 2);
    assert_eq!(reopened.config_row_name(&rows[1]).unwrap(), "Big");
    assert_eq!(
        reopened.config_row_id(&rows[1]).unwrap(),
        d.config_row_id(&r2).unwrap()
    );
    let p2 = common::param(&reopened, "len");
    assert!((reopened.parameter_value(p2).unwrap() - 3.0).abs() < 1e-9);
    assert!(reopened.is_configured_design());
}

mod joints {
    use super::code;
    use cw_design::Design;
    use cw_design::assemblies::api::AssemblyKey;
    use cw_design::assemblies::geometry::JointGeometry;
    use cw_design::assemblies::input::JointSide;
    use cw_design::configurations::table::FeatureAspect;
    use cw_design::construction::{ConstructionEntity, OriginItem};
    use cw_design::types::{OccurrencePath, translation};

    fn occurrence(d: &mut Design, x: f64) -> OccurrencePath {
        let r = d.root_component_key();
        d.add_new_component(r, translation(x, 0.0, 0.0))
            .unwrap()
            .into()
    }

    fn origin_point(d: &Design, o: &OccurrencePath) -> JointGeometry {
        let c = d.occurrence_component(o.clone()).unwrap();
        let k = d.origin_construction(c, OriginItem::Point).unwrap();
        let proxy = d.construction_create_for_assembly_context(&k, o).unwrap();
        JointGeometry::create_by_point(Some(&ConstructionEntity::Construction(proxy))).unwrap()
    }

    fn x_of(d: &Design, o: &OccurrencePath) -> f64 {
        d.occurrence_transform2(o.clone()).unwrap()[3]
    }

    /// A point 2 cm up the z axis of an occurrence's component, seen through it.
    fn raised_point(d: &mut Design, o: &OccurrencePath) -> JointGeometry {
        let comp = d.occurrence_component(o.clone()).unwrap();
        let plane = |d: &Design, item| {
            ConstructionEntity::Construction(d.origin_construction(comp, item).unwrap())
        };
        let mut input = d.create_construction_plane_input(comp, None).unwrap();
        input
            .set_by_offset(
                d,
                &plane(d, OriginItem::XyPlane),
                &cw_design::ValueInput::Real(2.0),
            )
            .unwrap();
        let offset = d.add_construction_plane(&input).unwrap();
        let mut input = d.create_construction_point_input(comp, None).unwrap();
        input
            .set_by_three_planes(
                d,
                &ConstructionEntity::Construction(offset),
                &plane(d, OriginItem::XzPlane),
                &plane(d, OriginItem::YzPlane),
            )
            .unwrap();
        let point = d.add_construction_point(&input).unwrap();
        let proxy = d
            .construction_create_for_assembly_context(&point, o)
            .unwrap();
        JointGeometry::create_by_point(Some(&ConstructionEntity::Construction(proxy))).unwrap()
    }

    fn z_of(d: &Design, o: &OccurrencePath) -> f64 {
        d.occurrence_transform2(o.clone()).unwrap()[11]
    }

    /// A joint from the origin of `a` (at 0) to the grounded `b` (at 10), with a spare
    /// occurrence `c` at -50; also a point raised 2 cm in `a`.
    fn joined(d: &mut Design) -> (OccurrencePath, OccurrencePath, AssemblyKey, JointGeometry) {
        let c = occurrence(d, -50.0);
        let a = occurrence(d, 0.0);
        let raised = raised_point(d, &a);
        let b = occurrence(d, 10.0);
        d.set_occurrence_grounded(b.clone(), true).unwrap();
        let one = JointSide::Geometry(origin_point(d, &a));
        let two = JointSide::Geometry(origin_point(d, &b));
        let r = d.root_component_key();
        let input = d.create_joint_input(r, Some(one), Some(two)).unwrap();
        let j = d.add_joint(&input).unwrap();
        (c, a, j, raised)
    }

    #[test]
    fn flip_and_snap_columns_drive_the_joint() {
        let mut d = Design::new_parametric();
        let (c, a, j, raised) = joined(&mut d);
        let top = d.create_configured_design().unwrap();
        let flip = d
            .add_config_joint_aspect_column(&top, &j, FeatureAspect::JointFlip)
            .unwrap();
        let title = format!("{} Flip", d.assembly_name(&j).unwrap());
        assert_eq!(d.config_column_title(&flip).unwrap(), title);
        let snap = d
            .add_config_joint_aspect_column(&top, &j, FeatureAspect::JointSnapOne)
            .unwrap();
        // Adding the snap-one column adds nothing else.
        assert_eq!(d.config_columns(&top).unwrap().len(), 3);
        // One default snap, unnamed, read as "<joint> Snap 1"; every row uses it.
        let snaps = d.config_snaps(&snap).unwrap();
        assert_eq!(snaps.len(), 1);
        let joint_name = d.assembly_name(&j).unwrap();
        assert_eq!(
            d.config_snap_name(&snaps[0]).unwrap(),
            format!("{joint_name} Snap 1")
        );
        let r1 = d.config_row_item(&top, 0).unwrap();
        let cell1 = d.config_row_cell(&r1, 2).unwrap();
        assert_eq!(d.config_cell_snap(&cell1).unwrap(), snaps[0]);
        // A flip cell starts from the joint.
        let f1 = d.config_row_cell(&r1, 1).unwrap();
        assert!(!d.config_cell_aspect_bool(&f1).unwrap());
        // Snaps need the joint rolled back.
        let other = raised;
        assert_eq!(code(d.add_config_snap(&snap, "", &other)), 3);
        // Re-submitting the joint's own geometry returns the existing snap.
        let own = origin_point(&d, &a);
        assert_eq!(d.add_config_snap(&snap, "", &own).unwrap(), snaps[0]);
        let entry = d.assembly_timeline_object(&j).unwrap().unwrap();
        d.roll_to(entry, true).unwrap();
        // Geometry from another occurrence is refused.
        let foreign = origin_point(&d, &c);
        assert_eq!(code(d.add_config_snap(&snap, "", &foreign)), 3);
        let new = d.add_config_snap(&snap, "", &other).unwrap();
        assert_eq!(d.config_snap_name(&new).unwrap(), "New Snap");
        // The new snap goes in front of the default one.
        assert_eq!(
            d.config_snaps(&snap).unwrap(),
            vec![new.clone(), snaps[0].clone()]
        );
        assert_eq!(code(d.add_config_snap(&snap, "New Snap", &own)), 3);
        // A snap no row uses can be deleted; one in use cannot.
        assert_eq!(code(d.delete_config_snap(&snaps[0])), 3);
        // Only the joint's current snap can be renamed.
        assert_eq!(code(d.set_config_snap_name(&new, "Other")), 3);
        d.set_config_snap_name(&snaps[0], "Home").unwrap();
        assert_eq!(
            d.config_snap_by_name(&snap, "Home").unwrap(),
            Some(snaps[0].clone())
        );
        assert_eq!(code(d.config_snap_by_name(&snap, "")), 2);
        d.move_to_end().unwrap();
        // A second row snapping side one onto the other occurrence's origin.
        let r2 = d.add_config_row(&top, "").unwrap();
        let cell2 = d.config_row_cell(&r2, 2).unwrap();
        d.set_config_cell_snap(&cell2, &new).unwrap();
        // Setting the snap the cell already holds succeeds at once.
        assert!(d.set_config_cell_snap(&cell2, &new).unwrap());
        // Side one is now the raised point: a sits 2 cm lower.
        assert!((x_of(&d, &a) - 10.0).abs() < 1e-6);
        assert!((z_of(&d, &a) + 2.0).abs() < 1e-6, "{}", z_of(&d, &a));
        d.activate_config_row(&r1).unwrap();
        assert!(z_of(&d, &a).abs() < 1e-6);
        let f2 = d.config_row_cell(&r2, 1).unwrap();
        d.set_config_cell_aspect_bool(&f2, true).unwrap();
        assert!(!d.joint_is_flipped(&j).unwrap());
        d.activate_config_row(&r2).unwrap();
        assert!(d.joint_is_flipped(&j).unwrap());
    }
}

mod builtin {
    use super::{code, feature};
    use cw_design::Design;
    use cw_design::configurations::builtin::AssetEntity;
    use cw_design::configurations::table::TableKind;
    use cw_features::FeatureClass;

    #[test]
    fn material_and_appearance_tables_start_with_a_root_column() {
        let mut d = Design::new_parametric();
        feature(&mut d, FeatureClass::Box, &[]);
        let root = d.root_component_key();
        let body = d.component_bodies(root).unwrap()[0];
        let top = d.create_configured_design().unwrap();
        let mat = d.config_builtin_table(TableKind::Material).unwrap();
        // An empty built-in table reads as having no columns or rows.
        assert!(d.config_columns(&mat).unwrap().is_empty());
        assert_eq!(code(d.clear_builtin_table(&mat)), 2);
        assert_eq!(
            d.config_table_name(&mat).unwrap(),
            "Physical Material Themes"
        );
        let col = d
            .add_config_material_column(&AssetEntity::Body(body))
            .unwrap();
        // The root column comes first, then the body; one row "Theme 1".
        let cols = d.config_columns(&mat).unwrap();
        assert_eq!(cols.len(), 2);
        assert_eq!(cols[1], col);
        assert_eq!(
            d.config_column_asset_entity(&cols[0]).unwrap(),
            AssetEntity::Component(root)
        );
        assert_eq!(code(d.delete_config_column(&cols[0])), 3);
        assert_eq!(code(d.set_config_column_title(&cols[0], "X")), 3);
        let theme_rows = d.config_rows(&mat).unwrap();
        assert_eq!(theme_rows.len(), 1);
        assert_eq!(d.config_row_name(&theme_rows[0]).unwrap(), "Theme 1");
        // The top table gained a theme column named after the table.
        let top_cols = d.config_columns(&top).unwrap();
        let theme_col = top_cols.last().unwrap();
        assert_eq!(
            d.config_column_title(theme_col).unwrap(),
            "Physical Material Themes"
        );
        assert_eq!(code(d.set_config_column_title(theme_col, "X")), 3);
        // Cells start with the current material; editing the active theme row's cell
        // assigns it.
        let cell = d.config_row_cell(&theme_rows[0], 1).unwrap();
        assert_eq!(
            d.config_cell_asset(&cell).unwrap().as_deref(),
            Some("Steel")
        );
        assert_eq!(code(d.set_config_cell_asset(&cell, None)), 3);
        d.set_config_cell_asset(&cell, Some("Aluminum")).unwrap();
        assert_eq!(d.body_material(body).unwrap(), "Aluminum");
        assert!(d.design_materials().contains(&"Aluminum".to_owned()));
        // A second theme row selected by a second configuration.
        let t2 = d.add_config_row(&mat, "").unwrap();
        assert_eq!(d.config_row_name(&t2).unwrap(), "Theme 2");
        let c2 = d.config_row_cell(&t2, 1).unwrap();
        d.set_config_cell_asset(&c2, Some("Brass")).unwrap();
        assert_eq!(d.body_material(body).unwrap(), "Aluminum");
        let r2 = d.add_config_row(&top, "").unwrap();
        let pick = d
            .config_row_cell_by_id(&r2, &d.config_column_id(theme_col).unwrap())
            .unwrap()
            .unwrap();
        d.set_config_cell_theme_row(&pick, &t2).unwrap();
        assert_eq!(d.body_material(body).unwrap(), "Brass");
        // Clearing removes the table and its theme column.
        d.clear_builtin_table(&mat).unwrap();
        assert_eq!(d.config_columns(&top).unwrap().len(), top_cols.len() - 1);
        assert!(d.config_columns(&mat).unwrap().is_empty());

        // Appearances: null inherits; an occurrence of a non-root component is fine.
        let app = d
            .add_config_appearance_column(&AssetEntity::Body(body))
            .unwrap();
        let at = d.config_builtin_table(TableKind::Appearance).unwrap();
        assert_eq!(d.config_columns(&at).unwrap().len(), 2);
        let row = d.config_rows(&at).unwrap()[0].clone();
        let cell = d
            .config_row_cell_by_id(&row, &d.config_column_id(&app).unwrap())
            .unwrap()
            .unwrap();
        assert_eq!(d.config_cell_asset(&cell).unwrap(), None);
        d.set_config_cell_asset(&cell, Some("Paint - Red")).unwrap();
        let owner = cw_design::assets::AppearanceOwner::Body(body.source(), body.ordinal());
        assert_eq!(
            d.appearance(&owner).unwrap().as_deref(),
            Some("Paint - Red")
        );
        d.set_config_cell_asset(&cell, None).unwrap();
        assert_eq!(d.appearance(&owner).unwrap(), None);

        // A built-in theme table takes other kinds of column too, and the column found
        // there answers a later add to the top table.
        let p = d
            .add_user_parameter("thick", &super::expr("2 mm"), "mm", "")
            .unwrap();
        let pc = d.add_config_parameter_column(&at, p).unwrap();
        assert_eq!(d.config_columns(&at).unwrap().len(), 3);
        let again = d.add_config_parameter_column(&top, p).unwrap();
        assert_eq!(
            d.config_column_id(&again).unwrap(),
            d.config_column_id(&pc).unwrap()
        );
    }

    #[test]
    fn rule_columns_need_a_component_with_that_rule() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        d.create_configured_design().unwrap();
        assert_eq!(
            code(d.add_config_rule_column(TableKind::SheetMetalRule, root)),
            3
        );
        d.set_component_sheet_metal_rule(root, "Steel (mm)")
            .unwrap();
        let col = d
            .add_config_rule_column(TableKind::SheetMetalRule, root)
            .unwrap();
        let t = d.config_builtin_table(TableKind::SheetMetalRule).unwrap();
        let row = d.config_rows(&t).unwrap()[0].clone();
        let cell = d
            .config_row_cell_by_id(&row, &d.config_column_id(&col).unwrap())
            .unwrap()
            .unwrap();
        assert_eq!(
            d.config_cell_asset(&cell).unwrap().as_deref(),
            Some("Steel (mm)")
        );
        d.set_config_cell_asset(&cell, Some("Aluminum (mm)"))
            .unwrap();
        assert_eq!(
            d.component_sheet_metal_rule(root).unwrap().as_deref(),
            Some("Aluminum (mm)")
        );
        assert_eq!(
            code(d.add_config_rule_column(TableKind::PlasticRule, root)),
            3
        );
    }
}

#[test]
fn insert_columns_switch_referenced_configurations() {
    use common::scratch_dir;
    use cw_design::types::IDENTITY;
    use cw_design::{Document, InsertMode, OccurrencePath};

    let dir = scratch_dir("config-insert");
    // A configured design with two configurations.
    let mut src = Design::new_parametric();
    let p = src
        .add_user_parameter("len", &expr("10 mm"), "mm", "")
        .unwrap();
    feature(&mut src, FeatureClass::Box, &[]);
    let stop = src.create_configured_design().unwrap();
    src.add_config_parameter_column(&stop, p).unwrap();
    src.add_config_row(&stop, "").unwrap();
    let srows = src.config_rows(&stop).unwrap();
    let first = src.config_row_id(&srows[0]).unwrap();
    let second = src.config_row_id(&srows[1]).unwrap();
    let configured = dir.join("Configured v1.c3d");
    Document::new(src).save_as(&configured, "v").unwrap();
    // A plain design.
    let mut plain = Design::new_parametric();
    feature(&mut plain, FeatureClass::Box, &[]);
    let standard = dir.join("Plain v1.c3d");
    Document::new(plain).save_as(&standard, "v").unwrap();

    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let occ: OccurrencePath = d
        .add_by_insert(root, &configured, IDENTITY, InsertMode::Referenced)
        .unwrap()
        .into();
    // The reference shows the configuration that was active when the design was saved.
    assert!(d.occurrence_is_configuration(&occ).unwrap());
    assert_eq!(
        d.occurrence_configuration_row(&occ).unwrap(),
        Some(second.clone())
    );
    assert!(d.occurrence_configured_file(&occ).unwrap().is_some());
    assert!(d.switch_configuration(&occ, &first).unwrap());
    assert_eq!(
        d.occurrence_configuration_row(&occ).unwrap(),
        Some(first.clone())
    );
    assert_eq!(code(d.switch_configuration(&occ, "no such row")), 3);

    let plain_occ: OccurrencePath = d
        .add_by_insert(root, &standard, IDENTITY, InsertMode::Referenced)
        .unwrap()
        .into();
    assert!(!d.occurrence_is_configuration(&plain_occ).unwrap());
    assert_eq!(code(d.switch_configuration(&plain_occ, &first)), 3);

    let top = d.create_configured_design().unwrap();
    // Insert columns take configured references only; standard columns the others.
    assert_eq!(code(d.add_config_insert_column(&top, &plain_occ)), 3);
    assert_eq!(code(d.add_config_insert_standard_column(&top, &occ)), 3);
    let col = d.add_config_insert_column(&top, &occ).unwrap();
    assert!(d.is_configured_design());
    assert_eq!(d.config_column_occurrence(&col).unwrap(), occ);
    let row = d.config_rows(&top).unwrap()[0].clone();
    let idx = d
        .config_columns(&top)
        .unwrap()
        .iter()
        .position(|c| *c == col)
        .unwrap();
    let cell = d.config_row_cell(&row, idx).unwrap();
    // The cell starts on the configuration the occurrence shows.
    assert_eq!(d.config_cell_insert_row(&cell).unwrap(), first);
    assert_eq!(code(d.set_config_cell_insert_row(&cell, "no such row")), 3);
    // Editing the active row's cell switches the occurrence.
    assert!(d.set_config_cell_insert_row(&cell, &second).unwrap());
    assert_eq!(
        d.occurrence_configuration_row(&occ).unwrap(),
        Some(second.clone())
    );
    // A new row copies the active row; activating the first row again follows its cell.
    let other = d.add_config_row(&top, "").unwrap();
    let ocell = d.config_row_cell(&other, idx).unwrap();
    assert_eq!(d.config_cell_insert_row(&ocell).unwrap(), second);
    assert!(d.set_config_cell_insert_row(&ocell, &first).unwrap());
    assert!(d.activate_config_row(&row).unwrap());
    assert_eq!(
        d.occurrence_configuration_row(&occ).unwrap(),
        Some(second.clone())
    );
    assert!(d.activate_config_row(&other).unwrap());
    assert_eq!(
        d.occurrence_configuration_row(&occ).unwrap(),
        Some(first.clone())
    );

    // Standard-design columns start with no replacement: the original design.
    let scol = d
        .add_config_insert_standard_column(&top, &plain_occ)
        .unwrap();
    assert!(d.config_replace_designs(&scol).unwrap().is_empty());
    assert_eq!(code(d.config_replace_design_by_id(&scol, "")), 3);
    assert_eq!(d.config_replace_design_by_id(&scol, "x").unwrap(), None);
    let sidx = d
        .config_columns(&top)
        .unwrap()
        .iter()
        .position(|c| *c == scol)
        .unwrap();
    let scell = d.config_row_cell(&other, sidx).unwrap();
    assert_eq!(d.config_cell_replace_design(&scell).unwrap(), None);
    // An insert cell member on a standard cell is refused.
    assert_eq!(code(d.config_cell_insert_row(&scell)), 3);
}

#[test]
fn rules_correct_configurations_and_report_statuses() {
    use cw_design::configurations::rules::manager::ModifyInput;
    use cw_design::configurations::rules::model::{
        ColumnBlock, Rule, RuleValue, SetOperator, Statement,
    };

    let mut d = Design::new_parametric();
    let p = d
        .add_user_parameter("len", &expr("10 mm"), "mm", "")
        .unwrap();
    let top = d.create_configured_design().unwrap();
    // No manager until the design is configured.
    assert!(!d.has_configuration_rules_manager());
    assert_eq!(code(d.get_config_rules()), 3);
    let col = d.add_config_parameter_column(&top, p).unwrap();
    assert!(d.has_configuration_rules_manager());
    let column_id = d.config_column_id(&col).unwrap();
    let mut block = ColumnBlock {
        block_id: String::new(),
        column_id,
        op_code: String::new(),
        value: Some(RuleValue::Number(2.0)),
    };
    block.set_set_operator(SetOperator::Minimum);
    let mut rule = Rule::create();
    rule.name = "At least 20 mm".into();
    rule.body = vec![Statement::Set(block)];
    // A second rule asks for a lower minimum than the first already set: a conflict.
    let mut looser = rule.clone();
    looser.name = "At least 10 mm".into();
    if let Statement::Set(b) = &mut looser.body[0] {
        b.value = Some(RuleValue::Number(1.0));
    }
    let mut input = ModifyInput::create();
    input.rules = vec![rule, looser];
    let r = d.modify_config_rules(&input).unwrap();
    let id = r.rules[0].id.clone();
    let id2 = r.rules[1].id.clone();
    // The active row is corrected to the minimum and so is the model.
    let row = d.config_rows(&top).unwrap()[0].clone();
    let cell = d.config_row_cell(&row, 1).unwrap();
    assert!((d.config_cell_value(&cell).unwrap() - 2.0).abs() < 1e-9);
    assert!((d.parameter_value(p).unwrap() - 2.0).abs() < 1e-9);
    let all = d.config_rule_statuses().unwrap();
    assert_eq!(
        (all.error_count, all.warning_count, all.info_count),
        (1, 0, 0)
    );
    assert_eq!(all.statuses[0].code, "ERR_CONSTRAIN");
    assert_eq!(all.statuses[0].rule_id, id2);
    let row_id = d.config_row_id(&row).unwrap();
    assert_eq!(all.statuses[0].configuration_id, row_id);
    // A rule without problems has an empty status list; an unknown one has none.
    assert!(
        d.config_rule_statuses_by_rule(&id)
            .unwrap()
            .unwrap()
            .statuses
            .is_empty()
    );
    assert!(d.config_rule_statuses_by_rule("nothing").unwrap().is_none());
    assert!(
        d.config_rule_statuses_by_configuration("nothing")
            .unwrap()
            .is_none()
    );
    assert_eq!(code(d.config_rule_statuses_by_rule("")), 3);
    // A cell edited below the minimum is corrected in the same step.
    d.set_config_cell_expression(&cell, "5 mm").unwrap();
    assert!((d.config_cell_value(&cell).unwrap() - 2.0).abs() < 1e-9);
    // Undo takes the rules away with their corrections.
    assert!(d.undo().unwrap());
    assert!(d.undo().unwrap());
    assert!(d.get_config_rules().unwrap().rules.is_empty());
    assert!((d.parameter_value(p).unwrap() - 1.0).abs() < 1e-9);
    assert!(d.redo().unwrap());
    assert_eq!(d.config_rule_by_id(&id).unwrap().name, "At least 20 mm");
    assert!(d.delete_config_rule(&id).unwrap());
    assert!(!d.delete_config_rule(&id).unwrap());
    assert!(d.config_rule_statuses().unwrap().statuses.is_empty());
}

#[test]
fn columns_find_their_cells_and_customize_only_theme_and_parameter_columns() {
    let mut d = Design::new_parametric();
    let p = d
        .add_user_parameter("len", &expr("10 mm"), "mm", "")
        .unwrap();
    let top = d.create_configured_design().unwrap();
    let col = d.add_config_parameter_column(&top, p).unwrap();
    let r2 = d.add_config_row(&top, "Long").unwrap();
    let cell = d.config_column_cell(&col, 1).unwrap();
    assert_eq!(d.config_cell_row(&cell).unwrap(), r2);
    assert_eq!(code(d.config_column_cell(&col, 2)), 3);
    let id = d.config_row_id(&r2).unwrap();
    assert_eq!(
        d.config_column_cell_by_row_id(&col, &id).unwrap(),
        Some(cell.clone())
    );
    assert_eq!(
        d.config_column_cell_by_row_name(&col, "Long").unwrap(),
        Some(cell)
    );
    assert_eq!(
        d.config_column_cell_by_row_name(&col, "Short").unwrap(),
        None
    );
    assert_eq!(code(d.config_column_cell_by_row_name(&col, "")), 3);

    // Only theme columns can be customized: custom parameters are off.
    assert_eq!(code(d.set_config_column_is_customized(&col, true)), 3);
    let part = d.config_column_item(&top, 0).unwrap();
    assert_eq!(code(d.set_config_column_is_customized(&part, true)), 3);
    d.add_custom_theme_table(std::slice::from_ref(&col))
        .unwrap();
    let theme = d
        .config_columns(&top)
        .unwrap()
        .into_iter()
        .find(|c| d.config_column_kind(c).unwrap() == ColumnKind::Theme)
        .unwrap();
    assert!(!d.config_column_is_customized(&theme).unwrap());
    assert!(d.set_config_column_is_customized(&theme, true).unwrap());
    assert!(d.config_column_is_customized(&theme).unwrap());
    assert!(d.undo().unwrap());
    assert!(!d.config_column_is_customized(&theme).unwrap());
}

#[test]
fn group_suppression_blocks_members_and_passes_to_them_on_ungroup() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["1", "0"]);
    let b = feature(&mut d, FeatureClass::Extrude, &["2", "0"]);
    let g = d.add_timeline_group(0, 1).unwrap();
    let top = d.create_configured_design().unwrap();
    let gc = d
        .add_config_suppress_column(&top, Entity::TimelineObject(g))
        .unwrap();
    // A member's suppression follows the configured group.
    assert_eq!(
        code(d.add_config_suppress_column(&top, Entity::Feature(a))),
        3
    );
    let r2 = d.add_config_row(&top, "").unwrap();
    let cell = d
        .config_row_cell_by_id(&r2, &d.config_column_id(&gc).unwrap())
        .unwrap()
        .unwrap();
    d.set_config_cell_is_suppressed(&cell, true).unwrap();
    // Removing the group keeps its members and gives each one the group's cells.
    d.delete_group(g, false).unwrap();
    let cols = d.config_columns(&top).unwrap();
    let members: Vec<_> = cols
        .iter()
        .filter_map(|c| d.config_column_feature(c).ok())
        .collect();
    assert_eq!(members, vec![a, b]);
    for c in &cols {
        if d.config_column_feature(c).is_err() {
            continue;
        }
        let id = d.config_column_id(c).unwrap();
        let cell = d.config_row_cell_by_id(&r2, &id).unwrap().unwrap();
        assert!(d.config_cell_is_suppressed(&cell).unwrap());
    }
    assert!(d.is_suppressed(a).unwrap() && d.is_suppressed(b).unwrap());
}
