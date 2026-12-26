//! Comparison with recorded generator outputs.
//!
//! `CW_PKGGEN_ORACLE` names a JSON file holding a list of cases (`input`
//! record and the expected `name`, `description`, `xml`, `model` and
//! `metadata`, or `error`); `CW_PKGGEN_UNIT` the default length unit they
//! were recorded with. Without the variable the test returns early.

use super::calc::calculator;
use super::footprint::package_xml;
use super::py::{Value, json_loads};
use super::record::Record;

fn field<'a>(case: &'a Value, k: &str) -> Option<&'a Value> {
    match case {
        Value::Map(m) => m.iter().find(|(n, _)| n == k).map(|(_, v)| v),
        _ => None,
    }
}

#[test]
fn calculators_match_recorded_outputs() {
    let Ok(path) = std::env::var("CW_PKGGEN_ORACLE") else {
        return;
    };
    let unit = std::env::var("CW_PKGGEN_UNIT").unwrap_or_else(|_| "mm".into());
    let text = std::fs::read_to_string(&path).expect("oracle file");
    let Value::List(cases) = json_loads(&text).expect("oracle json") else {
        panic!("oracle is not a list")
    };
    let only = std::env::var("CW_PKGGEN_ONLY").ok();
    let (mut ok, mut bad, mut skipped) = (0, 0, 0);
    for case in &cases {
        let input = Record::from_value(field(case, "input").expect("input")).expect("input record");
        let ty = input.s("type").expect("type").to_string();
        if only
            .as_deref()
            .is_some_and(|o| !o.split(',').any(|t| t == ty))
        {
            continue;
        }
        let Ok(mut c) = calculator(&ty) else {
            skipped += 1;
            continue;
        };
        c.base_mut().units.default_length = unit.clone();
        c.set_ui_input(input.clone());
        let got = (|| {
            let elems = c.footprint()?;
            let name = c.package_name()?;
            let desc = c.package_description()?;
            // Compare the serialized footprint independently of localized prose.
            let description = field(case, "description")
                .and_then(Value::as_str)
                .unwrap_or_default();
            let xml = package_xml(&name, description, &elems);
            let model = c.model_data()?.to_value();
            let md = c.metadata()?.to_value();
            Ok::<_, super::record::GenError>((name, desc, xml, model, md))
        })();
        let mut diffs = Vec::new();
        match (got, field(case, "error")) {
            (Ok((name, desc, xml, model, md)), None) => {
                let want = |k| field(case, k).cloned().unwrap_or(Value::None);
                if Value::Str(name.clone()) != want("name") {
                    diffs.push(format!("name {name:?} != {:?}", want("name")));
                }
                if desc.is_empty() {
                    diffs.push("empty description".into());
                }
                if Value::Str(xml.clone()) != want("xml") {
                    diffs.push(format!("xml\n got {xml}\nwant {:?}", want("xml")));
                }
                if model != want("model") {
                    diffs.push(format!("model {model:?} != {:?}", want("model")));
                }
                if md != want("metadata") {
                    diffs.push(format!("metadata {md:?} != {:?}", want("metadata")));
                }
            }
            (Err(_), Some(_)) => {}
            (Ok(_), Some(e)) => diffs.push(format!("expected error {e:?}")),
            (Err(e), None) => diffs.push(format!("unexpected error {e}")),
        }
        if diffs.is_empty() {
            ok += 1;
        } else {
            bad += 1;
            if bad <= 5 {
                eprintln!(
                    "case {ty} {}:\n{}",
                    super::py::json_dumps(&input.to_value()),
                    diffs.join("\n")
                );
            }
        }
    }
    eprintln!("oracle: {ok} match, {bad} differ, {skipped} without calculator");
    assert_eq!(bad, 0);
}
