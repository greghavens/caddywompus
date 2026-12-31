//! Tests of the 2D exporter against what it was recorded writing: the entities each
//! recorded document becomes, to the bit, and the whole DXF file, byte for byte.

use super::export2d::{
    BUILTIN_TEMPLATES, Document, DocumentEntity, Entity, Export2DUnit, GeometryCategory,
    LayerTemplate,
};
use cw_geom::Curve3D;
use cw_math::{Point3, Vector3};
use serde_json::Value;

/// A number of a vector: a JSON number or the bit pattern `"0x..."`.
fn num(v: &Value) -> f64 {
    match v.as_str().and_then(|s| s.strip_prefix("0x")) {
        Some(h) => f64::from_bits(u64::from_str_radix(h, 16).unwrap()),
        None => v.as_f64().unwrap(),
    }
}

fn point(v: &Value) -> Point3 {
    let a = v.as_array().unwrap();
    Point3::new(num(&a[0]), num(&a[1]), num(&a[2]))
}

fn vector(v: &Value) -> Vector3 {
    let p = point(v);
    Vector3::new(p.x, p.y, p.z)
}

/// An axis as the geometry library sets a unit vector: the length summed y, x, z and
/// the vector scaled by its reciprocal.
fn set_unit(v: Vector3) -> Vector3 {
    let l = (v.y * v.y + v.x * v.x + v.z * v.z).sqrt();
    if l > 1e-12 {
        Vector3::new(v.x * (1.0 / l), v.y * (1.0 / l), v.z * (1.0 / l))
    } else {
        v
    }
}

/// A curve of a curve list: `l` line, `a` arc, `e` elliptical arc, `p` polyline,
/// `n` NURBS curve.
fn curve(it: &Value) -> Curve3D {
    let a = it.as_array().unwrap();
    match a[0].as_str().unwrap() {
        "l" => Curve3D::Line(cw_geom::Line3D::create(point(&a[1]), point(&a[2])).unwrap()),
        "a" => Curve3D::Arc(
            cw_geom::Arc3D::create_by_center(
                point(&a[1]),
                vector(&a[2]),
                vector(&a[3]),
                num(&a[4]),
                num(&a[5]),
                num(&a[6]),
            )
            .unwrap(),
        ),
        "e" => {
            let maj = set_unit(vector(&a[2]));
            let min = set_unit(vector(&a[3]));
            Curve3D::EllipticalArc(cw_geom::EllipticalArc3D::from_frame(
                point(&a[1]),
                maj.cross(min),
                maj,
                min,
                num(&a[4]).abs(),
                num(&a[5]).abs(),
                num(&a[6]),
                num(&a[7]),
            ))
        }
        "p" => Curve3D::Polyline(
            cw_geom::Polyline3D::create(a[1].as_array().unwrap().iter().map(point).collect())
                .unwrap(),
        ),
        "n" => {
            let degree = usize::try_from(a[1].as_u64().unwrap()).unwrap();
            let pts: Vec<Point3> = a[2].as_array().unwrap().iter().map(point).collect();
            let knots: Vec<f64> = a[3].as_array().unwrap().iter().map(num).collect();
            let w: Vec<f64> = a[4].as_array().unwrap().iter().map(num).collect();
            let periodic = a[5].as_bool().unwrap();
            Curve3D::Nurbs(if w.is_empty() {
                cw_nurbs::NurbsCurve3::create_non_rational(&pts, degree, &knots, periodic).unwrap()
            } else {
                cw_nurbs::NurbsCurve3::create_rational(&pts, degree, &knots, &w, periodic).unwrap()
            })
        }
        other => panic!("unknown curve {other}"),
    }
}

/// The unit of a recorded unit code.
fn unit(code: i64) -> Export2DUnit {
    [
        Export2DUnit::Millimeter,
        Export2DUnit::Centimeter,
        Export2DUnit::Meter,
        Export2DUnit::Inch,
        Export2DUnit::Foot,
        Export2DUnit::Yard,
        Export2DUnit::Micron,
        Export2DUnit::Hectometer,
        Export2DUnit::Mile,
        Export2DUnit::Mil,
    ][usize::try_from(code).unwrap()]
}

fn category(v: &Value) -> GeometryCategory {
    GeometryCategory::from_code(i32::try_from(v.as_i64().unwrap()).unwrap()).unwrap()
}

/// Builds a recorded document under its template (a built-in one by name, a JSON one,
/// none for `null`, the default when unnamed): `X` (and each of `groups`) adds a curve list on a category's layer, `L`, `A`,
/// `C` and `E` add a line, an arc, a circle or an ellipse through the document's own
/// calls on the current layer, `G` picks the current layer by category, `P` adds a
/// point.
fn build(c: &Value) -> Document {
    let mut d = Document {
        units: Some(unit(c["units"].as_i64().unwrap())),
        ..Document::default()
    };
    match (c.get("js").and_then(Value::as_str), c.get("tpl")) {
        (Some(js), _) => d.apply_template(&LayerTemplate::from_json(js).unwrap()),
        (None, Some(Value::Null)) => {}
        (None, t) => {
            let name = match t.and_then(Value::as_str) {
                None | Some("Default") => BUILTIN_TEMPLATES[0],
                Some("Compatible") => BUILTIN_TEMPLATES[2],
                Some(name) => name,
            };
            d.apply_template(&LayerTemplate::builtin(name).unwrap());
        }
    }
    let mut layer = None;
    let z = Vector3::new(0.0, 0.0, 1.0);
    let x = Vector3::new(1.0, 0.0, 0.0);
    let mut ops: Vec<Value> = c
        .get("ops")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    for g in c
        .get("groups")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        ops.push(serde_json::json!(["X", g[0], g[1]]));
    }
    for op in &ops {
        let a = op.as_array().unwrap();
        match a[0].as_str().unwrap() {
            "G" => layer = d.layer_for_category(category(&a[1])),
            "X" => {
                layer = d.layer_for_category(category(&a[1]));
                let curves: Vec<Curve3D> = a[2].as_array().unwrap().iter().map(curve).collect();
                d.add_curves(&curves, layer.unwrap()).unwrap();
            }
            "P" => d.add_point(point(&a[1]), layer.unwrap()),
            "L" => {
                let line = cw_geom::Line3D::create(point(&a[1]), point(&a[2])).unwrap();
                d.add_curves(&[Curve3D::Line(line)], layer.unwrap())
                    .unwrap();
            }
            kind @ ("A" | "C" | "E") => {
                let c = match kind {
                    "A" => Curve3D::Arc(
                        cw_geom::Arc3D::create_by_center(
                            point(&a[1]),
                            z,
                            x,
                            num(&a[2]),
                            num(&a[3]),
                            num(&a[4]),
                        )
                        .unwrap(),
                    ),
                    "C" => Curve3D::Circle(
                        cw_geom::Circle3D::create_by_center(point(&a[1]), z, num(&a[2])).unwrap(),
                    ),
                    _ => {
                        let (maj, min) = (vector(&a[2]), vector(&a[3]));
                        let len = |v: Vector3| (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
                        let unit = |v: Vector3| {
                            let k = 1.0 / len(v);
                            Vector3::new(v.x * k, v.y * k, v.z * k)
                        };
                        let (ux, uy) = (set_unit(unit(maj)), set_unit(unit(min)));
                        Curve3D::EllipticalArc(cw_geom::EllipticalArc3D::from_frame(
                            point(&a[1]),
                            ux.cross(uy),
                            ux,
                            uy,
                            len(maj),
                            len(min),
                            num(&a[4]),
                            num(&a[5]),
                        ))
                    }
                };
                d.entities.push(DocumentEntity {
                    layer: layer.unwrap(),
                    entity: Entity::Curve(c),
                });
            }
            other => panic!("unknown op {other}"),
        }
    }
    d
}

/// Every recorded document gives the exporter's entities to the bit: lines evaluated
/// back from the modeler, arcs and ellipses through their angle repairs, chains
/// through the body transform, in every unit recorded.
#[test]
fn recorded_documents_give_the_recorded_entities() {
    let text = include_str!("export2d_vectors.txt");
    let mut docs = 0;
    let mut lines = text.lines().filter(|l| !l.starts_with('#')).peekable();
    while let Some(head) = lines.next() {
        let rest = head.strip_prefix("D ").unwrap();
        let (id, json) = rest.split_once(' ').unwrap();
        let c: Value = serde_json::from_str(json).unwrap();
        let mut want = Vec::new();
        while let Some(e) = lines.next_if(|l| l.starts_with("= ")) {
            want.push(e[2..].to_string());
        }
        let db = build(&c).to_database().unwrap();
        let got: Vec<String> = db
            .entities
            .iter()
            .map(|e| format!("{:?}", e.kind))
            .collect();
        assert_eq!(got, want, "{id}");
        docs += 1;
    }
    assert_eq!(docs, 609);
}

/// FNV-1a over the bytes.
fn fnv(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
        (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

fn guid(hex: &str) -> [u8; 16] {
    let mut b = [0u8; 16];
    for (i, x) in b.iter_mut().enumerate() {
        *x = u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap();
    }
    b
}

/// Every recorded document, written with the dates and identifiers the exporter used,
/// gives the exporter's file byte for byte: header, tables, blocks, entities and objects.
#[test]
fn recorded_documents_give_the_recorded_files() {
    use super::export2d_dxf::{Stamp, write};
    let text = include_str!("export2d_files.txt");
    let mut lines = text.lines().filter(|l| !l.starts_with('#'));
    let mut files = 0;
    while let Some(head) = lines.next() {
        let f: Vec<&str> = head.split(' ').collect();
        let c: Value = serde_json::from_str(lines.next().unwrap()).unwrap();
        let int = |i: usize| f[i].parse::<i32>().unwrap();
        let stamp = Stamp {
            local: (int(2), int(3)),
            universal: (int(4), int(5)),
            fingerprint: guid(f[6]),
            version: guid(f[7]),
            in_drawing: Some(f[8].parse().unwrap()),
            opened: 0,
        };
        let ours = write(&build(&c), &stamp).unwrap();
        assert_eq!(ours.len(), f[11].parse::<usize>().unwrap(), "file {}", f[1]);
        assert_eq!(
            format!("{:016x}", fnv(ours.as_bytes())),
            f[10],
            "file {}",
            f[1]
        );
        files += 1;
    }
    assert_eq!(files, 816);
}
