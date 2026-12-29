//! The drawing crate's documents as a [`DrawingSource`] of the PDF export
//! (translators-and-derivatives.md §8): each sheet's display list, in paper millimetres,
//! becomes the writer's sheet content.
//!
//! Strokes keep their colour, line weight and line type (as a dash pattern); circles and
//! arcs stay exact arcs; ellipses, splines and chains become polylines within
//! [`CURVE_TOLERANCE_MM`] of the curve; filled marks become fills; texts keep their face
//! (the installed TrueType face of the text's family, embedded, or else the closest
//! standard face), cap height, angle and anchoring,
//! with underlines drawn as lines; images are decoded and placed on their parallelogram,
//! with their transparency. An image that cannot be decoded is left out, as the drawing's
//! own export does.

use cw_drawing::drawing::{Drawing, SheetId};
use cw_drawing::geometry2d::ViewGeometry;
use cw_drawing::render::{Primitive, SheetPicture, TextAnchor, text_width_mm};
use cw_drawing::settings::Color;
use cw_math::Point2;

use super::pdf::{DrawingSource, Shape, Sheet, SheetItem, SheetLayer, StandardFont, TextFont};
use super::raster;
use crate::error::{Result, TranslatorError};

/// The largest distance (mm on paper) between a curve and the polyline written for it.
pub const CURVE_TOLERANCE_MM: f64 = 0.005;

fn failed(e: &cw_drawing::error::DrawingError) -> TranslatorError {
    TranslatorError::failed(format!("drawing: {e}"))
}

fn rgb(c: Color) -> [u8; 3] {
    [c.r, c.g, c.b]
}

fn xy(p: Point2) -> [f64; 2] {
    [p.x, p.y]
}

/// Segments that keep a circular sweep of `sweep` radians at radius `r` within the
/// tolerance.
fn segments_for(r: f64, sweep: f64) -> usize {
    if r.is_nan() || r <= CURVE_TOLERANCE_MM {
        return 1;
    }
    let step = 2.0 * (1.0 - CURVE_TOLERANCE_MM / r).acos();
    let n = (sweep.abs() / step.max(1e-6)).ceil();
    // Bounded so a huge curve cannot run away; 1e5 segments keep 5 µm up to a 1.6 km
    // radius.
    n.clamp(1.0, 1e5) as usize
}

/// The font of a text: the installed TrueType face of its family (embedded), else the
/// closest standard face.
fn text_font(family: &str, bold: bool, italic: bool) -> TextFont {
    super::system_fonts::system_font(family, bold, italic).map_or_else(
        || TextFont::Standard(StandardFont::for_family(family, bold, italic)),
        TextFont::Embedded,
    )
}

/// The width (mm) of a text at a cap height in its font.
fn text_width(
    face: &TextFont,
    family: &str,
    bold: bool,
    italic: bool,
    text: &str,
    height: f64,
) -> f64 {
    match face {
        TextFont::Embedded(f) => {
            let cap = if f.cap_height > 0 {
                f.scale_1000(f.cap_height)
            } else {
                718.0
            };
            let size = height * 1000.0 / cap;
            text.chars().map(|c| f.width_1000(c)).sum::<f64>() * size / 1000.0
        }
        TextFont::Standard(_) => text_width_mm(family, bold, italic, text, height),
    }
}

/// The writer's shape for a stroked view curve.
fn shape_of(g: &ViewGeometry) -> Shape {
    match g {
        ViewGeometry::Line { start, end } => Shape::Polyline {
            points: vec![xy(*start), xy(*end)],
            closed: false,
        },
        ViewGeometry::Arc {
            center,
            radius,
            start_angle,
            end_angle,
        } => Shape::Arc {
            center: xy(*center),
            radius: *radius,
            start: *start_angle,
            end: *end_angle,
        },
        ViewGeometry::Circle { center, radius } => Shape::Arc {
            center: xy(*center),
            radius: *radius,
            start: 0.0,
            end: std::f64::consts::TAU,
        },
        ViewGeometry::Ellipse {
            major, start, end, ..
        } => {
            // The major radius bounds the curvature radius from above; sampling at its
            // step keeps the minor-axis ends (the flattest parts) within tolerance and the
            // rest closer still.
            let n = segments_for(major.length(), end - start);
            let points = g.samples(n).into_iter().map(xy).collect();
            Shape::Polyline {
                points,
                closed: false,
            }
        }
        ViewGeometry::Spline { .. } | ViewGeometry::Polyline { .. } => Shape::Polyline {
            points: g.samples(1).into_iter().map(xy).collect(),
            closed: false,
        },
    }
}

/// Converts one display-list primitive to the writer's items (a text with an underline
/// gives two).
fn items_of(p: &Primitive, layer: usize, out: &mut Vec<SheetItem>) {
    match p {
        Primitive::Shape { geometry, stroke } => out.push(SheetItem {
            layer: Some(layer),
            color: rgb(stroke.color),
            line_weight: stroke.width,
            dashes: stroke.dashes(),
            shape: shape_of(geometry),
        }),
        Primitive::Fill { points, color } => out.push(SheetItem {
            layer: Some(layer),
            color: rgb(*color),
            line_weight: 0.0,
            dashes: Vec::new(),
            shape: Shape::Fill {
                rings: vec![points.iter().copied().map(xy).collect()],
            },
        }),
        Primitive::Text {
            position,
            height,
            angle,
            text,
            font,
            color,
            anchor,
            bold,
            italic,
            underline,
        } => {
            let face = text_font(font, *bold, *italic);
            let width = text_width(&face, font, *bold, *italic, text, *height);
            let shift = match anchor {
                TextAnchor::Left => 0.0,
                TextAnchor::Center => width / 2.0,
                TextAnchor::Right => width,
            };
            let dir = cw_math::Vector2::new(angle.cos(), angle.sin());
            let start = *position - dir * shift;
            out.push(SheetItem {
                layer: Some(layer),
                color: rgb(*color),
                line_weight: 0.0,
                dashes: Vec::new(),
                shape: Shape::Text {
                    origin: xy(start),
                    height: *height,
                    rotation: *angle,
                    text: text.clone(),
                    font: face,
                },
            });
            if *underline {
                let below = start - dir.perp() * (0.15 * height);
                out.push(SheetItem {
                    layer: Some(layer),
                    color: rgb(*color),
                    line_weight: 0.07 * height,
                    dashes: Vec::new(),
                    shape: Shape::Polyline {
                        points: vec![xy(below), xy(below + dir * width)],
                        closed: false,
                    },
                });
            }
        }
        Primitive::Image {
            data, origin, u, v, ..
        } => {
            let Ok(r) = raster::decode(data) else {
                return;
            };
            out.push(SheetItem {
                layer: Some(layer),
                color: [0, 0, 0],
                line_weight: 0.0,
                dashes: Vec::new(),
                shape: Shape::Image {
                    origin: xy(*origin),
                    u: [u.x, u.y],
                    v: [v.x, v.y],
                    px_width: r.width as usize,
                    px_height: r.height as usize,
                    alpha: r.has_alpha().then(|| r.alpha()),
                    rgb: r.rgb(),
                },
            });
        }
    }
}

/// The writer's sheet for one display list: the paper as the plot window, one layer per
/// display-list layer (all shown), the content in drawing order.
#[must_use]
pub fn sheet_of(pic: &SheetPicture) -> Sheet {
    let mut items = Vec::new();
    for (i, l) in pic.layers.iter().enumerate() {
        for p in &l.primitives {
            items_of(p, i, &mut items);
        }
    }
    Sheet {
        name: pic.name.clone(),
        width: pic.width,
        height: pic.height,
        frame: None,
        layers: pic
            .layers
            .iter()
            .map(|l| SheetLayer {
                name: l.name.clone(),
                visible: true,
            })
            .collect(),
        items,
    }
}

fn sheet_id(d: &Drawing, index: usize) -> Result<SheetId> {
    d.sheet_ids()
        .get(index)
        .copied()
        .ok_or_else(|| TranslatorError::invalid(format!("no sheet {}", index + 1)))
}

impl DrawingSource for Drawing {
    fn sheet_count(&self) -> usize {
        Drawing::sheet_count(self)
    }

    fn sheet(&self, index: usize) -> Result<Sheet> {
        let pic = self
            .render_sheet(sheet_id(self, index)?)
            .map_err(|e| failed(&e))?;
        Ok(sheet_of(&pic))
    }

    fn active_sheet(&self) -> usize {
        let active = Drawing::active_sheet(self);
        self.sheet_ids()
            .iter()
            .position(|&s| s == active)
            .unwrap_or(0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::formats::pdf::{PdfExportOptions, PdfSettings, PdfSheetsExport, export};
    use cw_drawing::drawing::SheetInput;
    use cw_drawing::enums::{DrawingStandardTypes, DrawingUnitTypes, LineTypes};
    use cw_drawing::render::{Layer, Stroke};
    use cw_math::Vector2;

    fn black() -> Color {
        Color {
            r: 0,
            g: 0,
            b: 0,
            a: 255,
        }
    }

    #[test]
    fn display_list_primitives_become_writer_items() {
        let png = raster::encode_png(&raster::Raster {
            width: 2,
            height: 1,
            rgba: vec![255, 0, 0, 255, 0, 0, 255, 128],
        });
        let stroke = Stroke {
            width: 0.5,
            color: Color {
                r: 10,
                g: 20,
                b: 30,
                a: 255,
            },
            line_type: LineTypes::Hidden,
            dash_scale: 2.0,
        };
        let pic = SheetPicture {
            name: "Sheet1".into(),
            width: 420.0,
            height: 297.0,
            layers: vec![
                Layer {
                    name: "Visible".into(),
                    primitives: vec![
                        Primitive::Shape {
                            geometry: ViewGeometry::Circle {
                                center: Point2::new(10.0, 10.0),
                                radius: 5.0,
                            },
                            stroke: stroke.clone(),
                        },
                        Primitive::Shape {
                            geometry: ViewGeometry::Ellipse {
                                center: Point2::new(0.0, 0.0),
                                major: Vector2::new(100.0, 0.0),
                                ratio: 0.5,
                                start: 0.0,
                                end: std::f64::consts::PI,
                            },
                            stroke: stroke.clone(),
                        },
                    ],
                },
                Layer {
                    name: "Notes".into(),
                    primitives: vec![
                        Primitive::Text {
                            position: Point2::new(100.0, 50.0),
                            height: 3.5,
                            angle: 0.0,
                            text: "NOTE".into(),
                            font: "Times New Roman".into(),
                            color: black(),
                            anchor: TextAnchor::Right,
                            bold: true,
                            italic: false,
                            underline: true,
                        },
                        Primitive::Fill {
                            points: vec![
                                Point2::new(0.0, 0.0),
                                Point2::new(1.0, 0.0),
                                Point2::new(0.0, 1.0),
                            ],
                            color: black(),
                        },
                        Primitive::Image {
                            data: std::sync::Arc::new(png),
                            origin: Point2::new(5.0, 6.0),
                            u: Vector2::new(20.0, 0.0),
                            v: Vector2::new(0.0, 10.0),
                            name: "logo.png".to_string(),
                            source: std::path::PathBuf::new(),
                            generated: false,
                        },
                        Primitive::Image {
                            data: std::sync::Arc::new(b"not an image".to_vec()),
                            origin: Point2::new(5.0, 6.0),
                            u: Vector2::new(20.0, 0.0),
                            v: Vector2::new(0.0, 10.0),
                            name: "broken.png".to_string(),
                            source: std::path::PathBuf::new(),
                            generated: false,
                        },
                    ],
                },
            ],
        };
        let s = sheet_of(&pic);
        assert_eq!((s.width, s.height, s.frame), (420.0, 297.0, None));
        assert_eq!(s.layers.len(), 2);
        assert!(s.layers.iter().all(|l| l.visible));
        // Circle, ellipse, text, underline, fill, image; the undecodable image is left out.
        assert_eq!(s.items.len(), 6);
        let circle = &s.items[0];
        assert_eq!(circle.layer, Some(0));
        assert_eq!(circle.color, [10, 20, 30]);
        assert_eq!(circle.line_weight, 0.5);
        // The hidden line type at dash scale 2.
        assert_eq!(circle.dashes, vec![12.7, -6.35]);
        assert!(
            matches!(circle.shape, Shape::Arc { radius: 5.0, start: 0.0, end, .. }
            if (end - std::f64::consts::TAU).abs() < 1e-15)
        );
        // The ellipse polyline stays within tolerance of the curve: every chord midpoint
        // is within the tolerance of the true ellipse.
        let Shape::Polyline { points, .. } = &s.items[1].shape else {
            panic!("ellipse");
        };
        assert!(points.len() > 50);
        for w in points.windows(2) {
            let m = [(w[0][0] + w[1][0]) / 2.0, (w[0][1] + w[1][1]) / 2.0];
            // Distance to the ellipse x²/100² + y²/50² = 1 along the ray from the centre.
            let k = ((m[0] / 100.0).powi(2) + (m[1] / 50.0).powi(2)).sqrt();
            let off = (1.0 - k) * m[0].hypot(m[1]);
            assert!((-1e-9..=CURVE_TOLERANCE_MM * 1.01).contains(&off), "{off}");
        }
        // Right-anchored text starts one text width before its position, in the bold
        // serif face; its underline runs under it.
        let face = text_font("Times New Roman", true, false);
        let width = text_width(&face, "Times New Roman", true, false, "NOTE", 3.5);
        let Shape::Text { origin, font, .. } = &s.items[2].shape else {
            panic!("text");
        };
        assert!((origin[0] - (100.0 - width)).abs() < 1e-12 && origin[1] == 50.0);
        assert_eq!(*font, face);
        // Without an installed face the bold serif standard face stands in.
        assert_eq!(
            TextFont::Standard(StandardFont::for_family("Times New Roman", true, false)),
            TextFont::Standard(StandardFont::TimesBold)
        );
        let Shape::Polyline { points, .. } = &s.items[3].shape else {
            panic!("underline");
        };
        assert!((points[1][0] - 100.0).abs() < 1e-12 && points[0][1] < 50.0);
        assert!(matches!(&s.items[4].shape, Shape::Fill { rings } if rings[0].len() == 3));
        let Shape::Image {
            origin,
            u,
            px_width,
            px_height,
            rgb,
            alpha,
            ..
        } = &s.items[5].shape
        else {
            panic!("image");
        };
        assert_eq!(
            (*origin, *u, *px_width, *px_height),
            ([5.0, 6.0], [20.0, 0.0], 2, 1)
        );
        assert_eq!(rgb, &vec![255, 0, 0, 0, 0, 255]);
        assert_eq!(alpha.as_deref(), Some(&[255u8, 128][..]));
    }

    #[test]
    fn embedded_text_is_measured_with_its_own_advances() {
        let f = std::sync::Arc::new(
            super::super::ttf::TrueTypeFont::parse(super::super::ttf::test_font()).unwrap(),
        );
        // Cap height 800 units: 8 mm of cap height is a 10 mm size; A + B = 1300 units.
        let w = text_width(&TextFont::Embedded(f), "Test Sans", false, false, "AB", 8.0);
        assert!((w - 13.0).abs() < 1e-12, "{w}");
    }

    #[test]
    fn drawing_documents_export_through_the_pdf_writer() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let first = cw_drawing::drawing::Drawing::active_sheet(&d);
        let mut input = d.create_text_input();
        input.text_value.append_text("GENERAL NOTE");
        input.placement_point = Some(cw_drawing::view::DrawingPoint::create(Point2::new(
            30.0, 250.0,
        )));
        d.add_text(first, &input).unwrap();
        d.add_sheet(&SheetInput {
            name: "Details".into(),
        })
        .unwrap();
        assert_eq!(DrawingSource::sheet_count(&d), 2);
        // The new sheet is the active one.
        assert_eq!(DrawingSource::active_sheet(&d), 1);
        let s = DrawingSource::sheet(&d, 0).unwrap();
        eprintln!(
            "TEXTS {:?}",
            s.items
                .iter()
                .filter_map(|i| if let Shape::Text { text, .. } = &i.shape {
                    Some(text.clone())
                } else {
                    None
                })
                .collect::<Vec<_>>()
        );
        // The display list sets text word by word.
        for word in ["GENERAL", "NOTE"] {
            assert!(
                s.items
                    .iter()
                    .any(|i| matches!(&i.shape, Shape::Text { text, .. } if text == word))
            );
        }
        assert!(DrawingSource::sheet(&d, 2).is_err());

        let dir = std::env::temp_dir().join(format!("cw-drawing-pdf-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut o = PdfExportOptions::new(dir.join("d.pdf")).unwrap();
        let path = export(&d, &o, &PdfSettings::default()).unwrap();
        let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap()).into_owned();
        assert_eq!(text.matches("/Type/Page/").count(), 2);
        assert!(text.contains("/Title(Details)"));
        // The drawing's layers are the document's optional content.
        assert!(text.contains("/Type/OCG"));
        o.sheets_to_export = PdfSheetsExport::Current;
        let path = export(&d, &o, &PdfSettings::default()).unwrap();
        let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap()).into_owned();
        assert_eq!(text.matches("/Type/Page/").count(), 1);
        assert!(text.contains("/Title(Details)") && !text.contains("/Title(Sheet1)"));
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
