//! A DXF writer for sheet display lists (AutoCAD 2000 text format, millimetres).
//!
//! Everything goes to model space at paper coordinates: one DXF layer per display-list
//! layer, the stroke's line type, true colour and the nearest standard line weight.
//! Lines, arcs, circles and ellipses keep their exact form; polylines become lightweight
//! polylines, and splines become either fit-point splines or polylines. Filled marks become
//! solids (a fan of triangles beyond four corners) and texts single-line texts. Raster
//! images are not written: a DXF image only references an external file.

use std::collections::BTreeSet;
use std::fmt::Write as _;

use cw_math::Point2;

use crate::enums::LineTypes;
use crate::geometry2d::ViewGeometry;
use crate::render::{Primitive, SheetPicture, Stroke, TextAnchor, dash_pattern_mm};
use crate::settings::Color;

/// DXF writer options.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DxfOptions {
    /// Write splines as spline entities (otherwise as polylines).
    pub splines_as_splines: bool,
}

/// The standard line weights of the format (hundredths of a millimetre).
const LINE_WEIGHTS: &[i32] = &[
    0, 5, 9, 13, 15, 18, 20, 25, 30, 35, 40, 50, 53, 60, 70, 80, 90, 100, 106, 120, 140, 158, 200,
    211,
];

/// The standard line weight closest to a width in millimetres.
#[must_use]
pub fn nearest_line_weight(width_mm: f64) -> i32 {
    let w = width_mm * 100.0;
    LINE_WEIGHTS
        .iter()
        .copied()
        .min_by(|a, b| {
            (f64::from(*a) - w)
                .abs()
                .total_cmp(&(f64::from(*b) - w).abs())
        })
        .unwrap_or(0)
}

/// Layer names may not hold `<>/\":;?*|=,` characters: they become underscores.
fn layer_name(name: &str) -> String {
    name.chars()
        .map(|c| {
            if "<>/\\\":;?*|=,`".contains(c) {
                '_'
            } else {
                c
            }
        })
        .collect()
}

fn true_color(c: Color) -> u32 {
    (u32::from(c.r) << 16) | (u32::from(c.g) << 8) | u32::from(c.b)
}

struct Writer {
    out: String,
    next_handle: u64,
}

impl Writer {
    fn pair(&mut self, code: i32, value: impl std::fmt::Display) {
        let _ = write!(self.out, "{code:>3}\n{value}\n");
    }

    fn real(&mut self, code: i32, v: f64) {
        let v = if v.abs() < 1e-12 { 0.0 } else { v };
        self.pair(
            code,
            format!("{v:.10}")
                .trim_end_matches('0')
                .trim_end_matches('.'),
        );
    }

    fn point(&mut self, code: i32, p: Point2) {
        self.real(code, p.x);
        self.real(code + 10, p.y);
        self.real(code + 20, 0.0);
    }

    fn handle(&mut self) -> String {
        let h = format!("{:X}", self.next_handle);
        self.next_handle += 1;
        h
    }
}

/// Handles fixed by the writer for the objects other objects point at.
struct Fixed {
    model_record: String,
    paper_record: String,
    model_layout: String,
    paper_layout: String,
    root_dict: String,
    layout_dict: String,
    group_dict: String,
}

/// Writes one display list as a DXF document.
#[must_use]
pub fn write_dxf(pic: &SheetPicture, options: &DxfOptions) -> String {
    let mut w = Writer {
        out: String::new(),
        next_handle: 0x20,
    };
    let fixed = Fixed {
        model_record: w.handle(),
        paper_record: w.handle(),
        model_layout: w.handle(),
        paper_layout: w.handle(),
        root_dict: w.handle(),
        layout_dict: w.handle(),
        group_dict: w.handle(),
    };
    let mut line_types: BTreeSet<&'static str> = BTreeSet::new();
    let mut patterns: Vec<(&'static str, &'static [f64])> = Vec::new();
    for p in pic.primitives() {
        if let Primitive::Shape { stroke, .. } = p
            && stroke.line_type != LineTypes::Continuous
            && line_types.insert(stroke.line_type.engine_name())
        {
            patterns.push((
                stroke.line_type.engine_name(),
                dash_pattern_mm(stroke.line_type),
            ));
        }
    }
    let mut entities = Writer {
        out: String::new(),
        next_handle: 0,
    };
    let mut handles = w.next_handle;
    for layer in &pic.layers {
        let name = layer_name(&layer.name);
        for p in &layer.primitives {
            entities.next_handle = handles;
            write_entity(&mut entities, &fixed, &name, p, options);
            handles = entities.next_handle;
        }
    }
    w.next_handle = handles;

    // Header.
    w.pair(0, "SECTION");
    w.pair(2, "HEADER");
    w.pair(9, "$ACADVER");
    w.pair(1, "AC1015");
    w.pair(9, "$INSUNITS");
    w.pair(70, 4);
    w.pair(9, "$MEASUREMENT");
    w.pair(70, 1);
    w.pair(9, "$EXTMIN");
    w.point(10, Point2::ORIGIN);
    w.pair(9, "$EXTMAX");
    w.point(10, Point2::new(pic.width, pic.height));
    w.pair(9, "$LIMMIN");
    w.real(10, 0.0);
    w.real(20, 0.0);
    w.pair(9, "$LIMMAX");
    w.real(10, pic.width);
    w.real(20, pic.height);
    w.pair(9, "$LWDISPLAY");
    w.pair(290, 1);
    // The seed is fixed after the tables are counted; reserve enough room below.
    let seed_at = w.out.len();
    w.pair(0, "ENDSEC");
    w.pair(0, "SECTION");
    w.pair(2, "CLASSES");
    w.pair(0, "ENDSEC");

    // Tables.
    w.pair(0, "SECTION");
    w.pair(2, "TABLES");
    let table = |w: &mut Writer, name: &str, count: usize, dim: bool| -> String {
        let h = w.handle();
        w.pair(0, "TABLE");
        w.pair(2, name);
        w.pair(5, &h);
        w.pair(330, 0);
        w.pair(100, "AcDbSymbolTable");
        w.pair(70, count);
        if dim {
            w.pair(100, "AcDbDimStyleTable");
        }
        h
    };
    let record = |w: &mut Writer, kind: &str, owner: &str, class: &str| {
        let h = w.handle();
        w.pair(0, kind);
        w.pair(if kind == "DIMSTYLE" { 105 } else { 5 }, &h);
        w.pair(330, owner);
        w.pair(100, "AcDbSymbolTableRecord");
        w.pair(100, class);
    };
    let t = table(&mut w, "VPORT", 1, false);
    record(&mut w, "VPORT", &t, "AcDbViewportTableRecord");
    w.pair(2, "*Active");
    w.pair(70, 0);
    w.real(10, 0.0);
    w.real(20, 0.0);
    w.real(11, 1.0);
    w.real(21, 1.0);
    w.real(12, pic.width / 2.0);
    w.real(22, pic.height / 2.0);
    w.real(40, pic.height);
    w.real(41, pic.width / pic.height.max(1e-9));
    w.pair(0, "ENDTAB");

    let t = table(&mut w, "LTYPE", 3 + patterns.len(), false);
    for name in ["ByBlock", "ByLayer", "Continuous"] {
        record(&mut w, "LTYPE", &t, "AcDbLinetypeTableRecord");
        w.pair(2, name);
        w.pair(70, 0);
        w.pair(
            3,
            if name == "Continuous" {
                "Solid line"
            } else {
                ""
            },
        );
        w.pair(72, 65);
        w.pair(73, 0);
        w.real(40, 0.0);
    }
    for (name, pattern) in &patterns {
        record(&mut w, "LTYPE", &t, "AcDbLinetypeTableRecord");
        w.pair(2, name);
        w.pair(70, 0);
        w.pair(3, name);
        w.pair(72, 65);
        w.pair(73, pattern.len());
        w.real(40, pattern.iter().map(|d| d.abs()).sum());
        for d in *pattern {
            w.real(49, *d);
            w.pair(74, 0);
        }
    }
    w.pair(0, "ENDTAB");

    let names: Vec<String> = std::iter::once("0".to_string())
        .chain(pic.layers.iter().map(|l| layer_name(&l.name)))
        .collect();
    let t = table(&mut w, "LAYER", names.len(), false);
    for name in &names {
        record(&mut w, "LAYER", &t, "AcDbLayerTableRecord");
        w.pair(2, name);
        w.pair(70, 0);
        w.pair(62, 7);
        w.pair(6, "Continuous");
        w.pair(370, -3);
    }
    w.pair(0, "ENDTAB");

    let t = table(&mut w, "STYLE", 1, false);
    record(&mut w, "STYLE", &t, "AcDbTextStyleTableRecord");
    w.pair(2, "Standard");
    w.pair(70, 0);
    w.real(40, 0.0);
    w.real(41, 1.0);
    w.real(50, 0.0);
    w.pair(71, 0);
    w.real(42, 2.5);
    w.pair(3, "arial.ttf");
    w.pair(4, "");
    w.pair(0, "ENDTAB");

    for name in ["VIEW", "UCS"] {
        table(&mut w, name, 0, false);
        w.pair(0, "ENDTAB");
    }
    let t = table(&mut w, "APPID", 1, false);
    record(&mut w, "APPID", &t, "AcDbRegAppTableRecord");
    w.pair(2, "ACAD");
    w.pair(70, 0);
    w.pair(0, "ENDTAB");

    let t = table(&mut w, "DIMSTYLE", 1, true);
    record(&mut w, "DIMSTYLE", &t, "AcDbDimStyleTableRecord");
    w.pair(2, "Standard");
    w.pair(70, 0);
    w.pair(0, "ENDTAB");

    let t = table(&mut w, "BLOCK_RECORD", 2, false);
    for (h, name, layout) in [
        (&fixed.model_record, "*Model_Space", &fixed.model_layout),
        (&fixed.paper_record, "*Paper_Space", &fixed.paper_layout),
    ] {
        w.pair(0, "BLOCK_RECORD");
        w.pair(5, h);
        w.pair(330, &t);
        w.pair(100, "AcDbSymbolTableRecord");
        w.pair(100, "AcDbBlockTableRecord");
        w.pair(2, name);
        w.pair(340, layout);
    }
    w.pair(0, "ENDTAB");
    w.pair(0, "ENDSEC");

    // Blocks.
    w.pair(0, "SECTION");
    w.pair(2, "BLOCKS");
    for (owner, name) in [
        (&fixed.model_record, "*Model_Space"),
        (&fixed.paper_record, "*Paper_Space"),
    ] {
        let h = w.handle();
        w.pair(0, "BLOCK");
        w.pair(5, &h);
        w.pair(330, owner);
        w.pair(100, "AcDbEntity");
        if name == "*Paper_Space" {
            w.pair(67, 1);
        }
        w.pair(8, "0");
        w.pair(100, "AcDbBlockBegin");
        w.pair(2, name);
        w.pair(70, 0);
        w.point(10, Point2::ORIGIN);
        w.pair(3, name);
        w.pair(1, "");
        let h = w.handle();
        w.pair(0, "ENDBLK");
        w.pair(5, &h);
        w.pair(330, owner);
        w.pair(100, "AcDbEntity");
        if name == "*Paper_Space" {
            w.pair(67, 1);
        }
        w.pair(8, "0");
        w.pair(100, "AcDbBlockEnd");
    }
    w.pair(0, "ENDSEC");

    // Entities.
    w.pair(0, "SECTION");
    w.pair(2, "ENTITIES");
    w.out.push_str(&entities.out);
    w.pair(0, "ENDSEC");

    // Objects: the root dictionary with the group and layout dictionaries and the two
    // layouts.
    w.pair(0, "SECTION");
    w.pair(2, "OBJECTS");
    w.pair(0, "DICTIONARY");
    w.pair(5, &fixed.root_dict);
    w.pair(330, 0);
    w.pair(100, "AcDbDictionary");
    w.pair(281, 1);
    w.pair(3, "ACAD_GROUP");
    w.pair(350, &fixed.group_dict);
    w.pair(3, "ACAD_LAYOUT");
    w.pair(350, &fixed.layout_dict);
    w.pair(0, "DICTIONARY");
    w.pair(5, &fixed.group_dict);
    w.pair(330, &fixed.root_dict);
    w.pair(100, "AcDbDictionary");
    w.pair(281, 1);
    w.pair(0, "DICTIONARY");
    w.pair(5, &fixed.layout_dict);
    w.pair(330, &fixed.root_dict);
    w.pair(100, "AcDbDictionary");
    w.pair(281, 1);
    w.pair(3, "Model");
    w.pair(350, &fixed.model_layout);
    w.pair(3, "Layout1");
    w.pair(350, &fixed.paper_layout);
    for (h, name, order, record) in [
        (&fixed.model_layout, "Model", 0, &fixed.model_record),
        (&fixed.paper_layout, "Layout1", 1, &fixed.paper_record),
    ] {
        w.pair(0, "LAYOUT");
        w.pair(5, h);
        w.pair(330, &fixed.layout_dict);
        w.pair(100, "AcDbPlotSettings");
        w.pair(1, "");
        w.pair(2, "none_device");
        w.pair(4, "");
        w.pair(6, "");
        for code in [40, 41, 42, 43] {
            w.real(code, 0.0);
        }
        w.real(44, pic.width);
        w.real(45, pic.height);
        for code in [46, 47, 48, 49] {
            w.real(code, 0.0);
        }
        w.real(140, 0.0);
        w.real(141, 0.0);
        w.real(142, 1.0);
        w.real(143, 1.0);
        w.pair(70, 688);
        w.pair(72, 1);
        w.pair(73, 0);
        w.pair(74, 5);
        w.pair(7, "");
        w.pair(75, 16);
        w.real(147, 1.0);
        w.real(148, 0.0);
        w.real(149, 0.0);
        w.pair(100, "AcDbLayout");
        w.pair(1, name);
        w.pair(70, 1);
        w.pair(71, order);
        w.real(10, 0.0);
        w.real(20, 0.0);
        w.real(11, pic.width);
        w.real(21, pic.height);
        w.point(12, Point2::ORIGIN);
        w.point(14, Point2::ORIGIN);
        w.point(15, Point2::new(pic.width, pic.height));
        w.real(146, 0.0);
        w.point(13, Point2::ORIGIN);
        w.real(16, 1.0);
        w.real(26, 0.0);
        w.real(36, 0.0);
        w.real(17, 0.0);
        w.real(27, 1.0);
        w.real(37, 0.0);
        w.pair(76, 0);
        w.pair(330, record);
    }
    w.pair(0, "ENDSEC");
    w.pair(0, "EOF");

    let seed = format!("  9\n$HANDSEED\n  5\n{:X}\n", w.next_handle);
    w.out.insert_str(seed_at, &seed);
    w.out
}

fn common(w: &mut Writer, f: &Fixed, kind: &str, layer: &str) {
    let h = w.handle();
    w.pair(0, kind);
    w.pair(5, &h);
    w.pair(330, &f.model_record);
    w.pair(100, "AcDbEntity");
    w.pair(8, layer);
}

fn styled(w: &mut Writer, f: &Fixed, kind: &str, layer: &str, s: &Stroke) {
    common(w, f, kind, layer);
    w.pair(6, s.line_type.engine_name());
    w.pair(62, 7);
    w.pair(420, true_color(s.color));
    w.pair(370, nearest_line_weight(s.width));
    if s.dash_scale != 1.0 {
        w.real(48, s.dash_scale);
    }
}

fn polyline(w: &mut Writer, f: &Fixed, layer: &str, s: &Stroke, pts: &[Point2], closed: bool) {
    styled(w, f, "LWPOLYLINE", layer, s);
    w.pair(100, "AcDbPolyline");
    w.pair(90, pts.len());
    w.pair(70, i32::from(closed));
    for p in pts {
        w.real(10, p.x);
        w.real(20, p.y);
    }
}

fn write_entity(w: &mut Writer, f: &Fixed, layer: &str, p: &Primitive, o: &DxfOptions) {
    match p {
        Primitive::Shape { geometry, stroke } => match geometry {
            ViewGeometry::Line { start, end } => {
                styled(w, f, "LINE", layer, stroke);
                w.pair(100, "AcDbLine");
                w.point(10, *start);
                w.point(11, *end);
            }
            ViewGeometry::Circle { center, radius } => {
                styled(w, f, "CIRCLE", layer, stroke);
                w.pair(100, "AcDbCircle");
                w.point(10, *center);
                w.real(40, *radius);
            }
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => {
                styled(w, f, "ARC", layer, stroke);
                w.pair(100, "AcDbCircle");
                w.point(10, *center);
                w.real(40, *radius);
                w.pair(100, "AcDbArc");
                w.real(50, start_angle.to_degrees());
                w.real(51, end_angle.to_degrees());
            }
            ViewGeometry::Ellipse {
                center,
                major,
                ratio,
                start,
                end,
            } => {
                styled(w, f, "ELLIPSE", layer, stroke);
                w.pair(100, "AcDbEllipse");
                w.point(10, *center);
                w.real(11, major.x);
                w.real(21, major.y);
                w.real(31, 0.0);
                w.real(210, 0.0);
                w.real(220, 0.0);
                w.real(230, 1.0);
                w.real(40, *ratio);
                w.real(41, *start);
                w.real(42, *end);
            }
            ViewGeometry::Spline { points, .. } if o.splines_as_splines && points.len() >= 2 => {
                styled(w, f, "SPLINE", layer, stroke);
                w.pair(100, "AcDbSpline");
                w.real(210, 0.0);
                w.real(220, 0.0);
                w.real(230, 1.0);
                w.pair(70, 8);
                w.pair(71, 3);
                w.pair(72, 0);
                w.pair(73, 0);
                w.pair(74, points.len());
                w.real(44, 1e-10);
                for q in points {
                    w.point(11, *q);
                }
            }
            ViewGeometry::Spline { .. } => {
                polyline(w, f, layer, stroke, &geometry.samples(64), false);
            }
            ViewGeometry::Polyline { points } => polyline(w, f, layer, stroke, points, false),
        },
        Primitive::Fill { points, color } => {
            if points.len() < 3 {
                return;
            }
            let solid = |w: &mut Writer, a: Point2, b: Point2, c: Point2, d: Point2| {
                common(w, f, "SOLID", layer);
                w.pair(62, 7);
                w.pair(420, true_color(*color));
                w.pair(100, "AcDbTrace");
                w.point(10, a);
                w.point(11, b);
                // Solid corners run in a Z order: the third and fourth swap places.
                w.point(12, d);
                w.point(13, c);
            };
            if points.len() == 4 {
                solid(w, points[0], points[1], points[2], points[3]);
            } else {
                for i in 1..points.len() - 1 {
                    solid(w, points[0], points[i], points[i + 1], points[i + 1]);
                }
            }
        }
        Primitive::Text {
            position,
            height,
            angle,
            text,
            color,
            anchor,
            ..
        } => {
            common(w, f, "TEXT", layer);
            w.pair(62, 7);
            w.pair(420, true_color(*color));
            w.pair(100, "AcDbText");
            w.point(10, *position);
            w.real(40, *height);
            w.pair(1, text.replace(['\n', '\r'], " "));
            w.real(50, angle.to_degrees());
            w.pair(7, "Standard");
            let h = match anchor {
                TextAnchor::Left => 0,
                TextAnchor::Center => 1,
                TextAnchor::Right => 2,
            };
            if h != 0 {
                w.pair(72, h);
                w.point(11, *position);
            }
            w.pair(100, "AcDbText");
        }
        Primitive::Image { .. } => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::Layer;

    fn pic() -> SheetPicture {
        let stroke = Stroke {
            width: 0.35,
            color: Color::BLACK,
            line_type: LineTypes::Hidden2,
            dash_scale: 1.0,
        };
        SheetPicture {
            name: "Sheet1".into(),
            width: 420.0,
            height: 297.0,
            layers: vec![Layer {
                name: "Visible".into(),
                primitives: vec![
                    Primitive::Shape {
                        geometry: ViewGeometry::Line {
                            start: Point2::ORIGIN,
                            end: Point2::new(10.0, 0.0),
                        },
                        stroke: stroke.clone(),
                    },
                    Primitive::Shape {
                        geometry: ViewGeometry::Spline {
                            points: vec![
                                Point2::ORIGIN,
                                Point2::new(1.0, 1.0),
                                Point2::new(2.0, 0.0),
                            ],
                            center: None,
                        },
                        stroke,
                    },
                    Primitive::Fill {
                        points: vec![Point2::ORIGIN, Point2::new(1.0, 0.0), Point2::new(0.0, 1.0)],
                        color: Color::BLACK,
                    },
                ],
            }],
        }
    }

    #[test]
    fn writes_sections_and_entities() {
        let text = write_dxf(&pic(), &DxfOptions::default());
        for needle in [
            "AC1015",
            "$HANDSEED",
            "HIDDEN2",
            "LINE",
            "LWPOLYLINE",
            "SOLID",
            "*Model_Space",
            "ACAD_LAYOUT",
        ] {
            assert!(text.contains(needle), "{needle}");
        }
        assert!(!text.contains("\nSPLINE\n"));
        let text = write_dxf(
            &pic(),
            &DxfOptions {
                splines_as_splines: true,
            },
        );
        assert!(text.contains("\nSPLINE\n"));
        // Group codes and values alternate: an even number of lines.
        assert_eq!(text.lines().count() % 2, 0);
        assert!(text.trim_end().ends_with("EOF"));
    }

    #[test]
    fn line_weights_snap() {
        assert_eq!(nearest_line_weight(0.35), 35);
        assert_eq!(nearest_line_weight(0.7), 70);
        assert_eq!(nearest_line_weight(0.09), 9);
        assert_eq!(layer_name("a/b:c"), "a_b_c");
    }
}
