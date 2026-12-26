//! Parameters (design-structure.md §6): user and model parameters, the setters and their
//! codes, deletion, `modifyParameters`, and CSV export/import.

mod common;

use common::{close, feature, param, scratch_dir};
use cw_design::{Design, ParameterValueType, RowStatus, ValueInput, last_error};
use cw_features::FeatureClass;

fn expr(s: &str) -> ValueInput {
    ValueInput::Expression(s.into())
}

#[test]
fn user_parameter_creation() {
    let mut d = Design::new_parametric();
    // A real value is in internal units of the unit's type.
    let a = d
        .add_user_parameter("a", &ValueInput::Real(5.0), "in", "")
        .unwrap();
    // The value is stored as an expression in the unit with 7 decimals.
    assert!((d.parameter_value(a).unwrap() - 5.0).abs() < 1e-6);
    // A string's bare numbers are read in the given unit.
    let b = d.add_user_parameter("b", &expr("5"), "in", "").unwrap();
    close(d.parameter_value(b).unwrap(), 12.7);
    assert_eq!(d.parameter_expression(b).unwrap(), "5 in");
    // Empty units: a unitless parameter. A string is passed on as typed, unchecked, and
    // read as a unitless value.
    let c = d
        .add_user_parameter("cu", &ValueInput::Real(3.0), "", "")
        .unwrap();
    assert_eq!(d.parameter_unit(c).unwrap(), "");
    close(d.parameter_value(c).unwrap(), 3.0);
    let c2 = d.add_user_parameter("c2", &expr("3"), "", "").unwrap();
    assert_eq!(d.parameter_unit(c2).unwrap(), "");
    close(d.parameter_value(c2).unwrap(), 3.0);
    assert_eq!(d.parameter_expression(c2).unwrap(), "3");
    // A length with empty units is created too, but in error: its value is 0.
    let c3 = d.add_user_parameter("c3", &expr("3 mm"), "", "").unwrap();
    assert_eq!(d.parameter_expression(c3).unwrap(), "3 mm");
    assert_eq!(d.parameter_value(c3).unwrap(), 0.0);
    // The expression setter checks units, so it refuses the same length.
    assert_eq!(
        d.set_parameter_expression(c2, "3 mm")
            .unwrap_err()
            .code()
            .value(),
        3
    );
    // Text.
    let t = d
        .add_user_parameter("t", &expr("'hello'"), "Text", "")
        .unwrap();
    assert_eq!(d.parameter_value_type(t).unwrap(), ParameterValueType::Text);
    assert_eq!(d.parameter_text_value(t).unwrap(), "hello");
    assert_eq!(d.parameter_value(t).unwrap_err().code().value(), 3);
    // Boolean-like words are unitless numbers.
    let f = d
        .add_user_parameter("flag1", &expr("true"), "", "")
        .unwrap();
    close(d.parameter_value(f).unwrap(), 1.0);
    // Failures: boolean input, bad name and duplicate are bad calls (3); with a unit given,
    // a bad expression and a unit mismatch fail its standardization (6).
    for (name, v, unit, code) in [
        ("x", ValueInput::Boolean(true), "mm", 3),
        ("1x", expr("1"), "mm", 3),
        // A unit name is not a parameter name, in any case: the reference refuses `c`, `f`
        // (read as `F`) and `IN`.
        ("c", expr("1"), "mm", 3),
        ("f", expr("1"), "mm", 3),
        ("IN", expr("1"), "mm", 3),
        ("a", expr("1"), "mm", 3),
        ("y", expr("1 +"), "mm", 6),
        ("z", expr("1 kg"), "mm", 6),
    ] {
        assert_eq!(
            d.add_user_parameter(name, &v, unit, "")
                .unwrap_err()
                .code()
                .value(),
            code,
            "{name}"
        );
    }
    assert_eq!(d.user_parameters().len(), 7);
}

#[test]
fn names_consume_the_counter() {
    let mut d = Design::new_parametric();
    d.add_user_parameter("w", &expr("1"), "mm", "").unwrap();
    feature(&mut d, FeatureClass::Extrude, &["w"]);
    let names: Vec<String> = d
        .all_parameters()
        .into_iter()
        .map(|p| d.parameter_name(p).unwrap())
        .collect();
    assert_eq!(names, ["w", "d2", "d3"]);
    // Deleting never frees a number.
    let x = d.add_user_parameter("x", &expr("1"), "mm", "").unwrap();
    d.delete_parameter(x).unwrap();
    let e = feature(&mut d, FeatureClass::Extrude, &[]);
    let p = d.entry_parameters(e);
    assert_eq!(d.parameter_name(p[0]).unwrap(), "d5");
    assert_eq!(
        d.parameter_role(p[0]).unwrap().as_deref(),
        Some("AlongDistance")
    );
    assert_eq!(d.parameter_created_by(p[0]).unwrap(), Some(e));
    assert!(!d.is_user_parameter(p[0]).unwrap());
}

#[test]
fn setters_report_their_codes() {
    let mut d = Design::new_parametric();
    let a = d.add_user_parameter("a", &expr("1"), "mm", "").unwrap();
    let b = d.add_user_parameter("b", &expr("a * 2"), "mm", "").unwrap();
    // Every expression failure is code 3: cycles, self references, syntax.
    assert_eq!(
        d.set_parameter_expression(a, "b")
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert_eq!(last_error().0, 3);
    assert_eq!(
        d.set_parameter_expression(a, "a")
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert_eq!(
        d.set_parameter_expression(a, "1 +")
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert_eq!(
        d.set_parameter_value(a, f64::NAN)
            .unwrap_err()
            .code()
            .value(),
        3
    );
    d.set_parameter_value(a, 0.5).unwrap();
    close(d.parameter_value(b).unwrap(), 1.0);
    // Rename follows into references.
    d.set_parameter_name(a, "len").unwrap();
    assert_eq!(d.parameter_expression(b).unwrap(), "len * 2");
    // A duplicate name is skipped: true, no error, the name stays.
    assert!(d.set_parameter_name(a, "b").unwrap());
    assert_eq!(last_error().0, 0);
    assert_eq!(d.parameter_name(a).unwrap(), "len");
    d.set_parameter_comment(a, "note").unwrap();
    d.set_parameter_favorite(a, true).unwrap();
    assert!(d.parameter_is_favorite(a).unwrap());
    assert_eq!(d.dependent_parameters(a).unwrap(), vec![b]);
    assert_eq!(d.dependency_parameters(b).unwrap(), vec![a]);
}

#[test]
fn deletion_rules() {
    let mut d = Design::new_parametric();
    let a = d.add_user_parameter("a", &expr("1"), "mm", "").unwrap();
    let e = feature(&mut d, FeatureClass::Extrude, &["a"]);
    // A referenced user parameter is not deleted: false without an error.
    assert!(!d.delete_parameter(a).unwrap());
    assert_eq!(last_error().0, 0);
    assert!(d.user_parameter_by_name(Some("a")).unwrap().is_some());
    // A model parameter with a live owner is not deletable.
    let m = d.entry_parameters(e)[0];
    assert!(!d.parameter_is_deletable(m).unwrap());
    assert_eq!(d.delete_parameter(m).unwrap_err().code().value(), 3);
    // A model parameter referenced elsewhere outlives its owner and becomes deletable once
    // unreferenced.
    let user = d
        .add_user_parameter("u", &expr("d2 + 1 mm"), "mm", "")
        .unwrap();
    assert!(d.delete_object(e).unwrap());
    let orphan = param(&d, "d2");
    assert_eq!(d.parameter_created_by(orphan).unwrap(), None);
    assert!(!d.parameter_is_deletable(orphan).unwrap());
    d.set_parameter_expression(user, "3").unwrap();
    assert!(d.parameter_is_deletable(orphan).unwrap());
    assert!(d.delete_parameter(orphan).unwrap());
    assert!(d.model_parameter_by_name(Some("d2")).unwrap().is_none());
    // The unreferenced sibling went with the owner.
    assert!(d.model_parameter_by_name(Some("d3")).unwrap().is_none());
    // Now the user parameter is unreferenced and deletes.
    assert!(d.delete_parameter(a).unwrap());
    assert!(d.user_parameter_by_name(Some("a")).unwrap().is_none());
}

#[test]
fn lookups_by_name() {
    let mut d = Design::new_parametric();
    d.add_user_parameter("a", &expr("1"), "mm", "").unwrap();
    assert_eq!(
        d.user_parameter_by_name(None).unwrap_err().code().value(),
        3
    );
    assert_eq!(
        d.user_parameter_by_name(Some(""))
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert!(d.model_parameter_by_name(Some("a")).unwrap().is_none());
    assert!(d.user_parameter_by_name(Some("zz")).unwrap().is_none());
}

#[test]
fn modify_parameters_is_all_or_nothing() {
    let mut d = Design::new_parametric();
    let a = d.add_user_parameter("a", &expr("1"), "mm", "").unwrap();
    let b = d.add_user_parameter("b", &expr("2"), "mm", "").unwrap();
    let t = d.add_user_parameter("t", &expr("'x'"), "Text", "").unwrap();
    // Unequal lengths, null entries.
    assert_eq!(
        d.modify_parameters(&[Some(a)], &[])
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert_eq!(
        d.modify_parameters(&[None], &[Some(expr("1"))])
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert_eq!(
        d.modify_parameters(&[Some(a)], &[None])
            .unwrap_err()
            .code()
            .value(),
        3
    );
    let other = Design::new_parametric();
    let _ = other;
    // One bad entry: nothing changes. An entry of a parameter with a unit is standardized in
    // it first, so text that does not parse is an expression error.
    let err = d
        .modify_parameters(&[Some(a), Some(b)], &[Some(expr("5")), Some(expr("1 +"))])
        .unwrap_err();
    assert_eq!(err.code().value(), 6);
    close(d.parameter_value(a).unwrap(), 0.1);
    // A good batch: strings are expressions, reals are internal values.
    d.modify_parameters(
        &[Some(a), Some(b), Some(t)],
        &[
            Some(expr("5")),
            Some(ValueInput::Real(1.0)),
            Some(expr("'y'")),
        ],
    )
    .unwrap();
    close(d.parameter_value(a).unwrap(), 0.5);
    close(d.parameter_value(b).unwrap(), 1.0);
    assert_eq!(d.parameter_text_value(t).unwrap(), "y");
    // Two empty arrays succeed and consume one undo step.
    let n = d.undo_labels().len();
    assert!(d.modify_parameters(&[], &[]).unwrap());
    assert_eq!(d.undo_labels().len(), n + 1);
}

#[test]
fn a_parameter_of_another_design_is_code_2_in_a_batch() {
    let mut d = Design::new_parametric();
    let mut other = Design::new_parametric();
    let foreign = other.add_user_parameter("a", &expr("1"), "mm", "").unwrap();
    assert_eq!(
        d.modify_parameters(&[Some(foreign)], &[Some(expr("1"))])
            .unwrap_err()
            .code()
            .value(),
        2
    );
    // Elsewhere a foreign handle is a bad call.
    assert_eq!(d.parameter_name(foreign).unwrap_err().code().value(), 3);
}

#[test]
fn unit_changes_keep_values() {
    let mut d = Design::new_parametric();
    let a = d.add_user_parameter("a", &expr("10"), "mm", "").unwrap();
    let e = feature(&mut d, FeatureClass::Extrude, &["a"]);
    d.set_unit_system(cw_units::UnitSystem::InchOunce.api_value())
        .unwrap();
    close(d.parameter_value(a).unwrap(), 1.0);
    // New model parameters are created in the design's length unit.
    let e2 = feature(&mut d, FeatureClass::Extrude, &["2"]);
    let p = d.entry_parameters(e2)[0];
    assert_eq!(d.parameter_unit(p).unwrap(), "in");
    close(d.parameter_value(p).unwrap(), 5.08);
    let _ = e;
}

#[test]
fn csv_round_trip_and_import_rules() {
    let dir = scratch_dir("csv");
    let mut d = Design::new_parametric();
    let a = d
        .add_user_parameter("a", &expr("10"), "mm", "plain")
        .unwrap();
    let b = d
        .add_user_parameter("b", &expr("a * 2"), "mm", "line one, \"two\"\nline three")
        .unwrap();
    d.set_parameter_favorite(b, true).unwrap();
    let t = d
        .add_user_parameter("t", &expr("'hi'"), "Text", "")
        .unwrap();
    let path = dir.join("p.csv");
    assert!(d.export_user_parameters(&[a, b, t], &path).unwrap());
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.starts_with("Name,Unit,Expression,Value,Comments,Favorite\n"));
    assert!(text.contains("b,mm,a * 2,20,"));

    // Import into a design that already has `a`: the clash is renamed, references in the
    // file resolve by name.
    let mut e = Design::new_parametric();
    e.add_user_parameter("a", &expr("1"), "mm", "").unwrap();
    let report = e.import_user_parameters(&path).unwrap();
    assert_eq!(
        report.rows,
        vec![
            (RowStatus::Imported, "a_1".to_owned()),
            (RowStatus::Imported, "b".to_owned()),
            (RowStatus::Imported, "t".to_owned()),
        ]
    );
    let b2 = param(&e, "b");
    assert!(e.parameter_is_favorite(b2).unwrap());
    assert_eq!(
        e.parameter_comment(b2).unwrap(),
        "line one, \"two\"\nline three"
    );
    // One undo step removes the whole import.
    assert!(e.undo().unwrap());
    assert_eq!(e.user_parameters().len(), 1);

    // Row validation.
    let bad = dir.join("bad.CSV");
    std::fs::write(
        &bad,
        "Name,Unit,Expression,Value,Comment,Favorite\n\
         ,,,,,\n\
         short,mm,1\n\
         fav,mm,1,,,maybe\n\
         ,mm,1,,,\n\
         9x,mm,1,,,\n\
         u,furlongs per,1,,,\n\
         dup,mm,1,,,\n\
         dup,mm,2,,,\n\
         noexpr,mm,,,,\n\
         broken,mm,1 +,,,\n\
         c1,mm,c2,,,\n\
         c2,mm,c1,,,\n\
         unk,mm,nothere,,,\n\
         dep,mm,dup + 1,,,\n\
         ok,mm,5,,,TRUE\n\
         later,mm,ok + 1 kg,,,\n",
    )
    .unwrap();
    let mut f = Design::new_parametric();
    let report = f.import_user_parameters(&bad).unwrap();
    let statuses: Vec<RowStatus> = report.rows.iter().map(|r| r.0).collect();
    assert_eq!(
        statuses,
        [
            RowStatus::EmptyRow,
            RowStatus::WrongFieldCount,
            RowStatus::BadFavorite,
            RowStatus::EmptyName,
            RowStatus::InvalidName,
            RowStatus::InvalidUnit,
            RowStatus::DuplicateName,
            RowStatus::DuplicateName,
            RowStatus::EmptyExpression,
            RowStatus::InvalidExpression,
            RowStatus::CyclicDependency,
            RowStatus::CyclicDependency,
            RowStatus::UnknownReference,
            RowStatus::ReferenceNotImported,
            RowStatus::Imported,
            RowStatus::ExpressionFailed,
        ]
    );
    let names: Vec<String> = f
        .user_parameters()
        .into_iter()
        .map(|p| f.parameter_name(p).unwrap())
        .collect();
    assert_eq!(names, ["ok"]);
    assert!(f.parameter_is_favorite(param(&f, "ok")).unwrap());

    // File-level failures.
    let txt = dir.join("p.txt");
    std::fs::copy(&path, &txt).unwrap();
    assert_eq!(
        f.import_user_parameters(&txt).unwrap_err().code().value(),
        3
    );
    let one = dir.join("one.csv");
    std::fs::write(&one, "Name,Unit,Expression,Value,Comment,Favorite\n").unwrap();
    assert_eq!(
        f.import_user_parameters(&one).unwrap_err().code().value(),
        3
    );
    let narrow = dir.join("narrow.csv");
    std::fs::write(&narrow, "Name,Unit\nx,mm\n").unwrap();
    assert_eq!(
        f.import_user_parameters(&narrow)
            .unwrap_err()
            .code()
            .value(),
        3
    );
    let latin = dir.join("latin.csv");
    std::fs::write(
        &latin,
        b"Name,Unit,Expression,Value,Comment,Favorite\n\xe9,mm,1,,,\n",
    )
    .unwrap();
    assert_eq!(
        f.import_user_parameters(&latin).unwrap_err().code().value(),
        3
    );
    let missing = dir.join("missing.csv");
    assert_eq!(
        f.import_user_parameters(&missing)
            .unwrap_err()
            .code()
            .value(),
        3
    );
    let _ = std::fs::remove_dir_all(&dir);
}
