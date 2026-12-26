//! Placement tables and grouped schematic parts.
use super::super::plot::{mirror, named, rot, transform, xy};
use super::*;
use std::collections::BTreeMap;
fn value<'a>(e: &'a E, variant: &str) -> Option<&'a str> {
    let selected = e
        .children_named("variant")
        .find(|v| v.attr("name") == Some(variant));
    if selected.is_some_and(|v| v.attr("populate") == Some("no"))
        || e.attr("populate") == Some("no")
    {
        return None;
    }
    Some(
        selected
            .and_then(|v| v.attr("value"))
            .or_else(|| e.attr("value"))
            .unwrap_or_default(),
    )
}
pub(super) fn placement(board: &E, back: bool, variant: &str, sep: char) -> String {
    let mut rows = BTreeMap::new();
    for e in board.child("elements").into_iter().flat_map(E::elements) {
        if mirror(e) != back {
            continue;
        }
        let Some(val) = value(e, variant) else {
            continue;
        };
        let mut center = xy(e);
        if let Some(package) = named(board, "libraries", e.attr("library"))
            .and_then(|l| named(l, "packages", e.attr("package")))
        {
            let mut lo = (f64::INFINITY, f64::INFINITY);
            let mut hi = (f64::NEG_INFINITY, f64::NEG_INFINITY);
            for pad in package
                .elements()
                .filter(|v| matches!(v.name.as_str(), "pad" | "smd"))
            {
                let (x, y) = xy(pad);
                lo = (lo.0.min(x), lo.1.min(y));
                hi = (hi.0.max(x), hi.1.max(y));
            }
            if lo.0.is_finite() {
                center = transform(
                    ((lo.0 + hi.0) / 2., (lo.1 + hi.1) / 2.),
                    center,
                    rot(e),
                    back,
                )
            }
        }
        let mm = |v: f64| (v * 320000.).round() * (1. / 320000.);
        let (x, y) = (mm(center.0), mm(center.1));
        let angle = rot(e).to_degrees();
        let name = e.attr("name").unwrap_or_default();
        let package = e.attr("package").unwrap_or_default();
        rows.insert(
            name,
            format!("{name}{sep}{x:.2}{sep}{y:.2}{sep}{angle:.2}{sep}{val}{sep}{package}\r\n"),
        );
    }
    rows.into_values().collect()
}
pub(super) fn bom(sch: &E, variant: &str, sep: char) -> String {
    let mut rows = BTreeMap::<_, Vec<_>>::new();
    for part in sch.child("parts").into_iter().flat_map(E::elements) {
        let Some(val) = value(part, variant) else {
            continue;
        };
        let set = part.attr("deviceset").unwrap_or_default();
        let device = part.attr("device").unwrap_or_default();
        let pkg = super::super::plot::named(sch, "libraries", part.attr("library"))
            .and_then(|lib| super::super::plot::named(lib, "devicesets", Some(set)))
            .and_then(|ds| super::super::plot::named(ds, "devices", Some(device)))
            .and_then(|d| d.attr("package"));
        if let Some(pkg) = pkg {
            rows.entry((val, set, device, pkg))
                .or_default()
                .push(part.attr("name").unwrap_or_default())
        }
    }
    let mut s = ["Qty", "Value", "Device", "Package", "Parts"].join(&sep.to_string());
    s.push_str("\r\n");
    for ((val, set, device, pkg), mut parts) in rows {
        parts.sort();
        s.push_str(&format!(
            "{}{sep}{val}{sep}{set}{device}{sep}{pkg}{sep}{}\r\n",
            parts.len(),
            parts.join(" ")
        ))
    }
    s
}
