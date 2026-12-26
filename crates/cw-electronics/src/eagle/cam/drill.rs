//! Excellon drill groups, keyed by span and actual tool diameter.
use super::super::plot::{mirror, n, named, rot, transform, xy};
use super::*;
use std::collections::BTreeMap;
type Tools = BTreeMap<i64, Vec<Point>>;
pub(super) fn render(board: &E, format: &Format, output: &Value) -> BTreeMap<(u64, u64), String> {
    let auto = output["type"] == "autodrills";
    let span = (
        output["layers"]["from"].as_u64().unwrap_or(1),
        output["layers"]["to"].as_u64().unwrap_or(16),
    );
    let mut groups = BTreeMap::<_, Tools>::new();
    if !auto {
        groups.entry(span).or_default();
    }
    let mut add = |e: &E, p: Point| {
        let kind = match e.name.as_str() {
            "pad" => "PTH",
            "hole" => "NPTH",
            "via" => "VIA",
            _ => return,
        };
        if !auto && output["drills"][kind] == false {
            return;
        }
        let range = e
            .attr("extent")
            .and_then(|s| s.split_once('-'))
            .and_then(|(a, b)| Some((a.parse().ok()?, b.parse().ok()?)))
            .unwrap_or((1, 16));
        if !auto && range != span {
            return;
        }
        let drill = n(e, "drill");
        if drill > 0. {
            groups
                .entry(range)
                .or_default()
                .entry((drill * 320000.).round() as i64)
                .or_default()
                .push(p)
        }
    };
    visit(board, &mut add);
    groups
        .into_iter()
        .map(|(span, tools)| {
            let mut s = format!(
                "M48\n;CreationDate,{}*%\nFMAT,2\nICI,OFF\n{},TZ,{}.{}\n",
                timestamp(),
                if format.inch { "INCH" } else { "METRIC" },
                "0".repeat(format.integer),
                "0".repeat(format.decimal)
            );
            for (i, d) in tools.keys().enumerate() {
                s.push_str(&format!(
                    "T{}C{:.*}\n",
                    tools.len() - i,
                    format.decimal,
                    *d as f64 / 320000. / format.unit()
                ))
            }
            s.push_str(if format.inch {
                "%\nG90\nM72\n"
            } else {
                "%\nG90\nM71\n"
            });
            for (i, points) in tools.values().rev().enumerate() {
                s.push_str(&format!("T{}\n", i + 1));
                for &p in points {
                    s.push_str(&format!("{}\n", format.coord(p, output)))
                }
            }
            s.push_str("M30\n");
            (span, s)
        })
        .collect()
}

pub(super) fn visit(board: &E, mut add: impl FnMut(&E, Point)) {
    if let Some(plain) = board.child("plain") {
        for e in plain.elements() {
            add(e, xy(e))
        }
    }
    if let Some(signals) = board.child("signals") {
        for e in signals.elements().flat_map(E::elements) {
            add(e, xy(e))
        }
    }
    if let Some(elements) = board.child("elements") {
        for item in elements.elements() {
            if let Some(package) = named(board, "libraries", item.attr("library"))
                .and_then(|lib| named(lib, "packages", item.attr("package")))
            {
                for e in package.elements() {
                    add(e, transform(xy(e), xy(item), rot(item), mirror(item)))
                }
            }
        }
    }
}
