//! Board geometry in model space, optionally split by signal.
use super::super::plot::Shape;
use super::*;
use cw_math::{Point3, Vector3};
use cw_translators::formats::{
    cad::{CadDatabase, CadEntity, CadKind, CadVersion},
    dxf::write_dxf,
};
pub(super) fn render(board: &E, fmt: &Format, o: &Value) -> Result<String> {
    let layers = o["layers"]
        .as_array()
        .ok_or_else(|| err("missing drawing layers"))?;
    let mut db = CadDatabase::new();
    db.insunits = if fmt.inch { 1 } else { 4 };
    db.measurement = i16::from(!fmt.inch);
    let point = |p| {
        let (x, y) = fmt.point(p, o);
        Point3::new(x, y, 0.)
    };
    let mut append = |part: &E, name: Option<&str>| {
        for (l, s) in flatten(board, board, part) {
            if !layers.iter().any(|id| id.as_u64() == Some(l as u64)) {
                continue;
            }
            let label = name.map_or_else(
                || l.to_string(),
                |v| {
                    v.replace(
                        [
                            '<', '>', '/', '\\', '"', ':', ';', '?', '*', '|', ',', '=', '\n', '\r',
                        ],
                        "_",
                    )
                },
            );
            let layer = db.layer(&label);
            let mut add = |kind| db.entities.push(CadEntity::new(layer, kind));
            match s {
                Shape::Path(v, ..) => {
                    for w in v.windows(2) {
                        add(CadKind::Line {
                            start: point(w[0]),
                            end: point(w[1]),
                        })
                    }
                }
                Shape::Disk(p, r, _) | Shape::Drill(p, r, _) => add(CadKind::Circle {
                    center: point(p),
                    radius: r
                        / fmt.unit()
                        / if matches!(s, Shape::Drill(..)) {
                            2.
                        } else {
                            1.
                        },
                    normal: Vector3::new(0., 0., 1.),
                }),
                Shape::Text(p, h, a, t) => {
                    let position = point(p);
                    let (sin, cos) = a.sin_cos();
                    let q = point((p.0 + cos, p.1 + sin));
                    for (i, line) in t.lines().rev().enumerate() {
                        let start = point((
                            p.0 - 1.5 * i as f64 * h * sin,
                            p.1 + 1.5 * i as f64 * h * cos,
                        ));
                        add(CadKind::Text {
                            position: start,
                            height: h / fmt.unit(),
                            rotation: (q.y - position.y).atan2(q.x - position.x),
                            text: line.into(),
                            halign: 0,
                            align: start,
                        })
                    }
                }
            }
        }
    };
    if o["signals_on_individual_layers"] == true {
        let mut rest = board.clone();
        if let Some(signals) = rest.child_mut("signals") {
            for s in signals.elements() {
                append(&E::new("signals").with_child(s.clone()), s.attr("name"))
            }
            signals.children.clear();
        }
        append(&rest, None)
    } else {
        append(board, None)
    }
    // the board's DXF exporter joins its lines with LF: no carriage returns and no line
    // ending after the last line (the writer escapes line breaks inside text values)
    let text = write_dxf(&db, CadVersion::R2018).replace("\r\n", "\n");
    Ok(text.strip_suffix('\n').unwrap_or(&text).to_owned())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn signals_can_be_split_and_converted_to_inches() {
        let file=EagleFile::parse(r#"<eagle><drawing><board><signals><signal name="net"><wire layer="1" x1="0" y1="0" x2="25.4" y2="0"/></signal></signals></board></drawing></eagle>"#).unwrap();
        let text = render(
            file.board().unwrap(),
            &Format {
                inch: true,
                integer: 2,
                decimal: 4,
            },
            &serde_json::json!({"signals_on_individual_layers":true,"layers":[1]}),
        )
        .unwrap();
        assert!(!text.contains('\r') && text.ends_with("\nEOF"), "{text}");
        let (db, _) = cw_translators::formats::dxf::read_dxf(text.as_bytes()).unwrap();
        assert_eq!(db.insunits, 1);
        assert_eq!(db.entities.len(), 1);
        assert_eq!(db.layers[db.entities[0].layer].name, "net");
        assert!(matches!(&db.entities[0].kind,CadKind::Line{end,..} if end.x==1.));
    }
}
