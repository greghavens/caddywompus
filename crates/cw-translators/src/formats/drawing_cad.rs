//! A drawing's sheets as a [`CadDatabase`], for the DWG export of drawings.
//!
//! Two flavours, as the export options name them: the full drawing ([`drawing_database`]),
//! each sheet a paper-space layout named after it, of its paper size, in sheet order and
//! opening on the active sheet; and the simplified drawing ([`sheet_database`]), the
//! active sheet alone in model space, as the layout export makes it.
//!
//! A sheet's content is the one the drawing's own DXF export writes: 1:1 paper
//! coordinates, in millimetres for ISO drawings and inches for ASME drawings, one layer per
//! display-list layer (styled by the first stroke drawn on it, or with the layer's fixed
//! default), each entity with the stroke's linetype, true colour, nearest standard line
//! weight and dash scale. Lines, arcs, circles and ellipses keep their exact form; splines
//! and polylines become lightweight polylines; filled marks become solids (a fan of
//! triangles beyond four corners); texts become single-line texts in the `Standard` style
//! (a TrueType face); raster images become image entities that reference their file by
//! name, and the export copies each file next to the drawing.

use cw_drawing::dxf::{DxfUnits, default_layer_style, layer_name, nearest_line_weight};
use cw_drawing::enums::LineTypes;
use cw_drawing::geometry2d::ViewGeometry;
use cw_drawing::render::{Primitive, SheetPicture, Stroke, TextAnchor, dash_pattern_mm};
use cw_drawing::settings::Color;
use cw_math::{Point2, Point3, Vector3};

use super::dxf_nurbs::GLOBAL_KNOT_TOLERANCE;

use std::path::Path;

use cw_drawing::drawing::Drawing;
use cw_drawing::enums::DWGFormats;
use cw_drawing::error::{DrawingError, DrawingResult};
use cw_drawing::export::{DwgExportOptions, DwgWriter, StagedFiles};

use super::cad::{
    CadColor, CadDatabase, CadEntity, CadImageDef, CadKind, CadLayer, CadLayout, CadLinetype,
    CadVersion, LwVertex, SplineFit,
};
use super::dwg::write_dwg;

/// The font file of the drawing's text style.
pub const DRAWING_TEXT_FONT: &str = "arial.ttf";

/// Splines are written as polylines through this many samples per span, as the drawing's
/// DXF export does.
const SPLINE_SAMPLES: usize = 64;

fn rgb(c: Color) -> CadColor {
    CadColor::Rgb([c.r, c.g, c.b])
}

/// Paper millimetres to file units.
struct Scale(f64);

impl Scale {
    fn p(&self, p: Point2) -> Point3 {
        Point3::new(p.x * self.0, p.y * self.0, 0.0)
    }

    fn l(&self, v: f64) -> f64 {
        v * self.0
    }
}

/// The CAD database of one sheet's display list in the given units, with the drawing's
/// linetype scale: the sheet in model space.
#[must_use]
pub fn sheet_database(pic: &SheetPicture, units: DxfUnits, line_type_scale: f64) -> CadDatabase {
    // the simplified drawing is flattened: a spline edge that fits a circle, an arc or a
    // line is written as that shape
    let (mut db, mut sheets) =
        tables_and_entities(std::slice::from_ref(pic), units, line_type_scale, true);
    db.entities = sheets.pop().unwrap_or_default();
    db
}

/// The CAD database of a whole drawing: each sheet a paper-space layout named after it, of
/// its paper size, in sheet order, the active sheet the active layout; model space is
/// empty.
#[must_use]
pub fn drawing_database(
    pics: &[SheetPicture],
    active: usize,
    units: DxfUnits,
    line_type_scale: f64,
) -> CadDatabase {
    let k = 1.0 / units.mm_per_unit();
    let (mut db, sheets) = tables_and_entities(pics, units, line_type_scale, false);
    db.layouts = pics
        .iter()
        .zip(sheets)
        .map(|(pic, entities)| CadLayout {
            name: pic.name.clone(),
            paper: [pic.width * k, pic.height * k],
            entities,
        })
        .collect();
    db.active_layout = active.min(pics.len().saturating_sub(1));
    db
}

/// The header values, linetypes, layers and image definitions the sheets need, and the
/// entities of each sheet.
fn tables_and_entities(
    pics: &[SheetPicture],
    units: DxfUnits,
    line_type_scale: f64,
    flatten: bool,
) -> (CadDatabase, Vec<Vec<CadEntity>>) {
    let k = Scale(1.0 / units.mm_per_unit());
    let inches = units == DxfUnits::Inches;
    let mut db = CadDatabase::new();
    db.insunits = if inches { 1 } else { 4 };
    db.measurement = i16::from(!inches);
    db.ltscale = line_type_scale;
    db.text_font = DRAWING_TEXT_FONT.into();

    // Linetypes: those the strokes use, then those the layer defaults name.
    let add_linetype = |db: &mut CadDatabase, t: LineTypes| {
        if t == LineTypes::Continuous || db.linetype_def(t.engine_name()).is_some() {
            return;
        }
        db.linetypes.push(CadLinetype {
            name: t.engine_name().into(),
            description: t.engine_name().into(),
            pattern: dash_pattern_mm(t).iter().map(|d| k.l(*d)).collect(),
        });
    };
    for p in pics.iter().flat_map(SheetPicture::primitives) {
        if let Primitive::Shape { stroke, .. } = p {
            add_linetype(&mut db, stroke.line_type);
        }
    }
    for l in pics.iter().flat_map(|p| &p.layers) {
        if let Some(t) = LineTypes::from_engine_name(default_layer_style(&layer_name(&l.name)).0) {
            add_linetype(&mut db, t);
        }
    }

    // Layers: a layer a setting styles takes the first stroke drawn on it (on any sheet,
    // in sheet order); the others keep their fixed defaults (a linetype without a pattern
    // is drawn continuous).
    for l in pics.iter().flat_map(|p| &p.layers) {
        let name = layer_name(&l.name);
        if db.find_layer(&name).is_some() {
            continue;
        }
        let mut layer = CadLayer::new(name.clone());
        let stroke = pics
            .iter()
            .flat_map(|p| &p.layers)
            .filter(|other| layer_name(&other.name) == name)
            .flat_map(|other| &other.primitives)
            .find_map(|p| match p {
                Primitive::Shape { stroke, .. } => Some(stroke),
                _ => None,
            });
        match stroke {
            Some(s) => {
                layer.true_color = Some([s.color.r, s.color.g, s.color.b]);
                layer.linetype = s.line_type.engine_name().into();
                layer.line_weight = weight(s.width);
            }
            None => {
                let (line_type, w) = default_layer_style(&name);
                layer.linetype = if db.linetype_def(line_type).is_some() {
                    line_type.into()
                } else {
                    "Continuous".into()
                };
                layer.line_weight = i16::try_from(w).unwrap_or(-3);
            }
        }
        db.layers.push(layer);
    }

    // Image definitions: each distinct file once, when its size can be read.
    let mut def_names: Vec<cw_drawing::dxf::ImageDefKey> = Vec::new();
    for pic in pics {
        for d in cw_drawing::dxf::image_definitions(pic) {
            if def_names.contains(&d.key) {
                continue;
            }
            if let Some((w, h)) = cw_drawing::image::image_pixel_size(&d.data) {
                db.images.push(CadImageDef {
                    file_name: d.name,
                    size: [f64::from(w), f64::from(h)],
                    // a generated shaded image is clear outside the bodies
                    transparent: d.generated,
                });
                def_names.push(d.key);
            }
        }
    }

    let sheets = pics
        .iter()
        .map(|pic| {
            let mut out = Vec::new();
            for l in &pic.layers {
                let layer = db.find_layer(&layer_name(&l.name)).unwrap_or(0);
                for p in &l.primitives {
                    entities(&mut out, layer, p, &k, &def_names, &db.images, flatten);
                }
            }
            out
        })
        .collect();
    (db, sheets)
}

fn weight(width_mm: f64) -> i16 {
    i16::try_from(nearest_line_weight(width_mm)).unwrap_or(0)
}

fn styled(layer: usize, s: &Stroke, kind: CadKind) -> CadEntity {
    let mut e = CadEntity::new(layer, kind);
    e.color = rgb(s.color);
    e.linetype = Some(s.line_type.engine_name().into());
    e.line_weight = Some(weight(s.width));
    e.linetype_scale = s.dash_scale;
    e
}

fn polyline(k: &Scale, pts: &[Point2], closed: bool) -> CadKind {
    CadKind::LwPolyline {
        vertices: pts
            .iter()
            .map(|p| LwVertex {
                x: k.l(p.x),
                y: k.l(p.y),
                bulge: 0.0,
            })
            .collect(),
        elevation: 0.0,
        normal: Vector3::new(0.0, 0.0, 1.0),
        closed,
    }
}

fn entities(
    out: &mut Vec<CadEntity>,
    layer: usize,
    p: &Primitive,
    k: &Scale,
    def_names: &[cw_drawing::dxf::ImageDefKey],
    defs: &[CadImageDef],
    flatten: bool,
) {
    let z = Vector3::new(0.0, 0.0, 1.0);
    match p {
        Primitive::Shape { geometry, stroke } => {
            let geometry = match geometry {
                ViewGeometry::Spline { fit: Some(fit), .. } if flatten => &**fit,
                g => g,
            };
            let kind =
                match geometry {
                    ViewGeometry::Line { start, end } => CadKind::Line {
                        start: k.p(*start),
                        end: k.p(*end),
                    },
                    ViewGeometry::Circle { center, radius } => CadKind::Circle {
                        center: k.p(*center),
                        radius: k.l(*radius),
                        normal: z,
                    },
                    ViewGeometry::Arc {
                        center,
                        radius,
                        start_angle,
                        end_angle,
                    } => CadKind::Arc {
                        center: k.p(*center),
                        radius: k.l(*radius),
                        start_angle: *start_angle,
                        end_angle: *end_angle,
                        normal: z,
                    },
                    ViewGeometry::Ellipse {
                        center,
                        major,
                        ratio,
                        start,
                        end,
                    } => CadKind::Ellipse {
                        center: k.p(*center),
                        major_axis: Vector3::new(k.l(major.x), k.l(major.y), 0.0),
                        normal: z,
                        ratio: *ratio,
                        start: *start,
                        end: *end,
                    },
                    ViewGeometry::Spline { nurbs: Some(n), .. } => {
                        let (closed, ends_match) = n.closure();
                        // the heights of a spline entity off the sheet's plane
                        let heights = n.entity.as_ref().and_then(|e| e.heights.as_ref());
                        let at = |q: Point2, z: Option<&f64>| {
                            let p = k.p(q);
                            Point3::new(p.x, p.y, k.l(z.copied().unwrap_or(0.0)))
                        };
                        CadKind::Spline {
                            degree: u32::try_from(n.degree).unwrap_or(u32::MAX),
                            knots: n.knots.clone(),
                            control_points: n
                                .control_points
                                .iter()
                                .enumerate()
                                .map(|(i, q)| at(*q, heights.and_then(|h| h.control.get(i))))
                                .collect(),
                            weighted_points: Vec::new(),
                            weights: n.weights.clone(),
                            rational: !n.weights.is_empty(),
                            // a spline entity of the drawing keeps its own tolerance, fit
                            // data and hull flag; a view's spline edge has none of them
                            knot_tolerance: n
                                .entity
                                .as_ref()
                                .map_or(GLOBAL_KNOT_TOLERANCE, |e| e.knot_tolerance),
                            closed,
                            periodic: n.periodic,
                            ends_match,
                            fit: n.entity.as_ref().and_then(|e| e.fit.as_ref()).map(|f| {
                                SplineFit {
                                    points: f
                                        .points
                                        .iter()
                                        .enumerate()
                                        .map(|(i, q)| at(*q, heights.and_then(|h| h.fit.get(i))))
                                        .collect(),
                                    start_tangent: Vector3::new(
                                        k.l(f.start_tangent.x),
                                        k.l(f.start_tangent.y),
                                        k.l(heights.map_or(0.0, |h| h.tangents[0])),
                                    ),
                                    end_tangent: Vector3::new(
                                        k.l(f.end_tangent.x),
                                        k.l(f.end_tangent.y),
                                        k.l(heights.map_or(0.0, |h| h.tangents[1])),
                                    ),
                                    tolerance: k.l(f.tolerance),
                                    parameterization: f.parameterization,
                                }
                            }),
                            control_hull: n.entity.as_ref().is_some_and(|e| e.control_hull),
                        }
                    }
                    ViewGeometry::Spline { .. } => {
                        polyline(k, &geometry.samples(SPLINE_SAMPLES), false)
                    }
                    ViewGeometry::Polyline { points } => polyline(k, points, false),
                };
            out.push(styled(layer, stroke, kind));
        }
        Primitive::Fill { points, color } => {
            if points.len() < 3 {
                return;
            }
            // Solid corners run in a Z order: the third and fourth swap places.
            let mut solid = |a: Point2, b: Point2, c: Point2, d: Point2| {
                let mut e = CadEntity::new(
                    layer,
                    CadKind::Solid {
                        corners: [k.p(a), k.p(b), k.p(d), k.p(c)],
                    },
                );
                e.color = rgb(*color);
                out.push(e);
            };
            if points.len() == 4 {
                solid(points[0], points[1], points[2], points[3]);
            } else {
                for i in 1..points.len() - 1 {
                    solid(points[0], points[i], points[i + 1], points[i + 1]);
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
            let halign = match anchor {
                TextAnchor::Left => 0,
                TextAnchor::Center => 1,
                TextAnchor::Right => 2,
            };
            let mut e = CadEntity::new(
                layer,
                CadKind::Text {
                    position: k.p(*position),
                    height: k.l(*height),
                    rotation: *angle,
                    text: text.replace(['\n', '\r'], " "),
                    halign,
                    align: k.p(*position),
                },
            );
            e.color = rgb(*color);
            out.push(e);
        }
        Primitive::Image {
            origin,
            u,
            v,
            name,
            source,
            ..
        } => {
            let named = cw_drawing::dxf::image_definition_key(name, source);
            let Some(definition) = def_names.iter().position(|n| *n == named) else {
                return;
            };
            let [pw, ph] = defs[definition].size;
            out.push(CadEntity::new(
                layer,
                CadKind::Image {
                    definition,
                    origin: k.p(*origin),
                    u: Vector3::new(k.l(u.x / pw), k.l(u.y / pw), 0.0),
                    v: Vector3::new(k.l(v.x / ph), k.l(v.y / ph), 0.0),
                },
            ));
        }
    }
}

/// The release of full drawing DWG files.
pub const DRAWING_DWG_VERSION: CadVersion = CadVersion::R2018;

/// The release of simplified drawing DWG files: the layout export runs with version 2013.
pub const SIMPLIFIED_DWG_VERSION: CadVersion = CadVersion::R2013;

/// The drawing DWG export: the translators' DWG writer behind the drawing crate's export
/// manager.
#[derive(Clone, Copy, Debug, Default)]
pub struct DrawingDwgWriter;

fn drawing_failed(what: impl std::fmt::Display) -> DrawingError {
    DrawingError::bad_call(format!("the export failed: {what}"))
}

impl DwgWriter for DrawingDwgWriter {
    fn write_dwg(&self, drawing: &Drawing, options: &DwgExportOptions) -> DrawingResult<()> {
        let line_type_scale = drawing
            .document_settings()
            .line_width_settings
            .line_type_scale();
        let units = drawing.export_units();
        let version = match options.format() {
            DWGFormats::Simplified => SIMPLIFIED_DWG_VERSION,
            DWGFormats::AutoCad => DRAWING_DWG_VERSION,
        };
        let folder = options
            .filename()
            .parent()
            .unwrap_or_else(|| Path::new("."));
        let (db, pictures) = match options.format() {
            DWGFormats::Simplified => {
                // The active sheet, as the layout export makes it: in model space.
                let mut pics = vec![drawing.render_sheet(drawing.active_sheet())?];
                cw_drawing::dxf::unique_image_names(&mut pics);
                (sheet_database(&pics[0], units, line_type_scale), pics)
            }
            DWGFormats::AutoCad => {
                // The whole drawing: every sheet a layout, opening on the active one.
                let ids = drawing.sheet_ids();
                let mut pics = ids
                    .iter()
                    .map(|&s| drawing.render_sheet(s))
                    .collect::<DrawingResult<Vec<_>>>()?;
                // a distinct image per file name across every sheet
                cw_drawing::dxf::unique_image_names(&mut pics);
                let active = ids
                    .iter()
                    .position(|&s| s == drawing.active_sheet())
                    .unwrap_or(0);
                (
                    drawing_database(&pics, active, units, line_type_scale),
                    pics,
                )
            }
        };
        let bytes = write_dwg(&db, version).map_err(drawing_failed)?;
        // Image files go next to the drawing, in the reference's order: the layout export
        // (Simplified) writes the drawing and then copies each placed image; the whole-drawing
        // export copies each placed image and then saves the drawing, so a failed save
        // leaves the copies. A placed image that cannot be copied is skipped. Generated
        // shaded images are written with the drawing: one that cannot be written fails the
        // export with no earlier file changed.
        let sidecars = cw_drawing::dxf::image_sidecars(&pictures);
        let placed_first = matches!(options.format(), DWGFormats::AutoCad);
        if placed_first {
            cw_drawing::dxf::write_placed_sidecars(&sidecars, folder);
        }
        let mut files = StagedFiles::default();
        for s in &sidecars {
            if let cw_drawing::dxf::Sidecar::Write {
                name,
                data,
                generated: true,
            } = s
                && files.stage(&folder.join(name), data).is_err()
            {
                return Err(drawing_failed(std::io::Error::other(
                    "a shaded view image could not be written",
                )));
            }
        }
        files
            .stage(options.filename(), &bytes)
            .and_then(|()| files.commit())
            .map_err(drawing_failed)?;
        if !placed_first {
            cw_drawing::dxf::write_placed_sidecars(&sidecars, folder);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::formats::raster;
    use cw_drawing::drawing::SheetInput;
    use cw_drawing::dxf::image_files;
    use cw_drawing::enums::{DrawingStandardTypes, DrawingUnitTypes};
    use cw_drawing::render::Layer;
    use cw_math::Vector2;

    fn color(r: u8, g: u8, b: u8) -> Color {
        Color { r, g, b, a: 255 }
    }

    fn picture() -> SheetPicture {
        let png = raster::encode_png(&raster::Raster {
            width: 4,
            height: 2,
            rgba: vec![255; 32],
        });
        let hidden = Stroke {
            width: 0.35,
            color: color(10, 20, 30),
            line_type: LineTypes::Hidden2,
            dash_scale: 2.0,
        };
        let p = Point2::new;
        let shape = |geometry| Primitive::Shape {
            geometry,
            stroke: hidden.clone(),
        };
        SheetPicture {
            name: "Sheet1".into(),
            width: 420.0,
            height: 297.0,
            layers: vec![
                Layer {
                    name: "Hidden".into(),
                    primitives: vec![
                        shape(ViewGeometry::Line {
                            start: p(0.0, 0.0),
                            end: p(25.4, 0.0),
                        }),
                        shape(ViewGeometry::Arc {
                            center: p(10.0, 10.0),
                            radius: 5.0,
                            start_angle: 0.0,
                            end_angle: 1.0,
                        }),
                        shape(ViewGeometry::Ellipse {
                            center: p(0.0, 0.0),
                            major: Vector2::new(20.0, 0.0),
                            ratio: 0.5,
                            start: 0.0,
                            end: std::f64::consts::TAU,
                        }),
                        shape(ViewGeometry::Polyline {
                            points: vec![p(0.0, 0.0), p(1.0, 1.0), p(2.0, 0.0)],
                        }),
                    ],
                },
                Layer {
                    name: "Notes/Text".into(),
                    primitives: vec![
                        Primitive::Text {
                            position: p(50.0, 60.0),
                            height: 3.5,
                            angle: 0.0,
                            text: "TWO\nLINES".into(),
                            font: "Arial".into(),
                            color: color(0, 0, 0),
                            anchor: TextAnchor::Center,
                            bold: false,
                            italic: false,
                            underline: false,
                        },
                        Primitive::Fill {
                            points: vec![p(0.0, 0.0), p(1.0, 0.0), p(1.0, 1.0)],
                            color: color(1, 2, 3),
                        },
                        Primitive::Fill {
                            points: vec![
                                p(0.0, 0.0),
                                p(2.0, 0.0),
                                p(3.0, 1.0),
                                p(2.0, 2.0),
                                p(0.0, 2.0),
                            ],
                            color: color(1, 2, 3),
                        },
                        Primitive::Image {
                            data: std::sync::Arc::new(png),
                            origin: p(100.0, 100.0),
                            u: Vector2::new(40.0, 0.0),
                            v: Vector2::new(0.0, 20.0),
                            name: "logo.png".into(),
                            source: std::path::PathBuf::new(),
                            generated: false,
                        },
                    ],
                },
                Layer {
                    name: "Smart Centers".into(),
                    primitives: Vec::new(),
                },
            ],
        }
    }

    #[test]
    fn different_images_sharing_a_file_name_get_files_of_their_own() {
        // two sheets place different pictures both named logo.png; a third repeats the first
        let other = raster::encode_png(&raster::Raster {
            width: 4,
            height: 2,
            rgba: vec![0; 32],
        });
        let mut pics = vec![picture(), picture(), picture()];
        for l in &mut pics[1].layers {
            for prim in &mut l.primitives {
                if let Primitive::Image { data, .. } = prim {
                    *data = std::sync::Arc::new(other.clone());
                }
            }
        }
        cw_drawing::dxf::unique_image_names(&mut pics);
        let names: Vec<String> = pics
            .iter()
            .map(|pic| image_files(pic).into_iter().next().unwrap().0)
            .collect();
        assert_eq!(names, ["logo.png", "logo_1.png", "logo.png"]);
        let db = drawing_database(&pics, 0, DxfUnits::Millimeters, 1.0);
        let defs: Vec<&str> = db.images.iter().map(|d| d.file_name.as_str()).collect();
        assert_eq!(defs, ["logo.png", "logo_1.png"]);
        let used: Vec<usize> = db
            .layouts
            .iter()
            .map(|l| {
                l.entities
                    .iter()
                    .find_map(|e| match e.kind {
                        CadKind::Image { definition, .. } => Some(definition),
                        _ => None,
                    })
                    .unwrap()
            })
            .collect();
        assert_eq!(used, [0, 1, 0]);
        // naming again changes nothing: every export of the drawing writes the same files
        let again = pics.clone();
        cw_drawing::dxf::unique_image_names(&mut pics);
        assert_eq!(pics, again);
    }

    #[test]
    fn only_the_simplified_drawing_writes_a_fitted_spline_as_its_fit() {
        let mut pic = picture();
        pic.layers[0].primitives.push(Primitive::Shape {
            geometry: ViewGeometry::Spline {
                points: vec![
                    Point2::new(30.0, 0.0),
                    Point2::new(31.0, 1.0),
                    Point2::new(32.0, 0.0),
                ],
                center: None,
                fit: Some(Box::new(ViewGeometry::Circle {
                    center: Point2::new(31.0, 0.0),
                    radius: 1.0,
                })),
                nurbs: None,
            },
            stroke: Stroke {
                width: 0.35,
                color: color(10, 20, 30),
                line_type: LineTypes::Hidden2,
                dash_scale: 2.0,
            },
        });
        let circles = |entities: &[CadEntity]| {
            entities
                .iter()
                .filter(|e| matches!(e.kind, CadKind::Circle { .. }))
                .count()
        };
        let polylines = |entities: &[CadEntity]| {
            entities
                .iter()
                .filter(|e| matches!(e.kind, CadKind::LwPolyline { .. }))
                .count()
        };
        // the simplified drawing is flattened: the spline becomes its circle
        let simplified = sheet_database(&pic, DxfUnits::Millimeters, 1.0);
        assert_eq!(circles(&simplified.entities), 1);
        assert_eq!(polylines(&simplified.entities), 1);
        // the full drawing keeps the spline (through its points)
        let full = drawing_database(std::slice::from_ref(&pic), 0, DxfUnits::Millimeters, 1.0);
        assert_eq!(circles(&full.layouts[0].entities), 0);
        assert_eq!(polylines(&full.layouts[0].entities), 2);
    }

    #[test]
    fn both_drawings_write_a_spline_with_its_curve_as_that_curve() {
        let mut pic = picture();
        pic.layers[0].primitives.push(Primitive::Shape {
            geometry: ViewGeometry::Spline {
                points: vec![Point2::new(30.0, 0.0), Point2::new(32.0, 0.0)],
                center: None,
                fit: None,
                nurbs: Some(Box::new(cw_drawing::geometry2d::PlaneNurbs {
                    degree: 2,
                    knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                    control_points: vec![
                        Point2::new(30.0, 0.0),
                        Point2::new(31.0, 1.0),
                        Point2::new(32.0, 0.0),
                    ],
                    weights: Vec::new(),
                    periodic: false,
                    entity: None,
                })),
            },
            stroke: Stroke {
                width: 0.35,
                color: color(10, 20, 30),
                line_type: LineTypes::Hidden2,
                dash_scale: 2.0,
            },
        });
        let spline = |entities: &[CadEntity]| {
            entities
                .iter()
                .find_map(|e| match &e.kind {
                    CadKind::Spline {
                        degree,
                        knots,
                        control_points,
                        ..
                    } => Some((*degree, knots.len(), control_points[1])),
                    _ => None,
                })
                .expect("a spline")
        };
        let simplified = sheet_database(&pic, DxfUnits::Millimeters, 1.0);
        let full = drawing_database(std::slice::from_ref(&pic), 0, DxfUnits::Millimeters, 1.0);
        for found in [
            spline(&simplified.entities),
            spline(&full.layouts[0].entities),
        ] {
            assert_eq!(found.0, 2);
            assert_eq!(found.1, 6);
            assert_eq!(found.2, Point3::new(31.0, 1.0, 0.0));
        }
        let flags = |entities: &[CadEntity]| {
            entities
                .iter()
                .find_map(|e| match &e.kind {
                    CadKind::Spline {
                        closed, periodic, ..
                    } => Some((*closed, *periodic)),
                    _ => None,
                })
                .expect("a spline")
        };
        // that open arch is open; a closed square (with a corner at its seam) is closed and
        // not periodic, in both drawings
        assert_eq!(flags(&simplified.entities), (false, false));
        let Primitive::Shape { geometry, .. } = pic.layers[0].primitives.last_mut().unwrap() else {
            panic!()
        };
        let ViewGeometry::Spline { nurbs, .. } = geometry else {
            panic!()
        };
        *nurbs = Some(Box::new(cw_drawing::geometry2d::PlaneNurbs {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0],
            control_points: vec![
                Point2::new(30.0, 0.0),
                Point2::new(31.0, 0.0),
                Point2::new(31.0, 1.0),
                Point2::new(30.0, 1.0),
                Point2::new(30.0, 0.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        }));
        let simplified = sheet_database(&pic, DxfUnits::Millimeters, 1.0);
        let full = drawing_database(std::slice::from_ref(&pic), 0, DxfUnits::Millimeters, 1.0);
        assert_eq!(flags(&simplified.entities), (true, false));
        assert_eq!(flags(&full.layouts[0].entities), (true, false));
    }

    #[test]
    fn sheet_content_becomes_cad_entities() {
        let db = sheet_database(&picture(), DxfUnits::Millimeters, 0.5);
        assert_eq!(db.insunits, 4);
        assert_eq!(db.measurement, 1);
        assert_eq!(db.ltscale, 0.5);
        assert_eq!(db.text_font, DRAWING_TEXT_FONT);
        let names: Vec<&str> = db.layers.iter().map(|l| l.name.as_str()).collect();
        assert_eq!(names, ["0", "Hidden", "Notes_Text", "Smart Centers"]);
        let hidden = &db.layers[1];
        assert_eq!(hidden.true_color, Some([10, 20, 30]));
        assert_eq!(hidden.linetype, "HIDDEN2");
        assert_eq!(hidden.line_weight, 35);
        // A layer without strokes keeps its default style, with its pattern defined.
        assert_eq!(db.layers[3].linetype, "CENTER2");
        assert_eq!(db.layers[3].line_weight, 25);
        let lts: Vec<&str> = db.linetypes.iter().map(|l| l.name.as_str()).collect();
        assert_eq!(lts, ["HIDDEN2", "CENTER2"]);
        assert_eq!(db.linetypes[0].pattern, dash_pattern_mm(LineTypes::Hidden2));
        assert_eq!(db.images.len(), 1);
        assert_eq!(db.images[0].size, [4.0, 2.0]);
        let kinds: Vec<&str> = db
            .entities
            .iter()
            .map(|e| match e.kind {
                CadKind::Line { .. } => "line",
                CadKind::Arc { .. } => "arc",
                CadKind::Ellipse { .. } => "ellipse",
                CadKind::LwPolyline { .. } => "lwpolyline",
                CadKind::Text { .. } => "text",
                CadKind::Solid { .. } => "solid",
                CadKind::Image { .. } => "image",
                _ => "other",
            })
            .collect();
        assert_eq!(
            kinds,
            [
                "line",
                "arc",
                "ellipse",
                "lwpolyline",
                "text",
                "solid",
                "solid",
                "solid",
                "solid",
                "image"
            ]
        );
        let line = &db.entities[0];
        assert_eq!(line.linetype.as_deref(), Some("HIDDEN2"));
        assert_eq!(line.line_weight, Some(35));
        assert_eq!(line.linetype_scale, 2.0);
        assert_eq!(line.color, CadColor::Rgb([10, 20, 30]));
        let CadKind::Text {
            text,
            halign,
            align,
            ..
        } = &db.entities[4].kind
        else {
            panic!()
        };
        assert_eq!((text.as_str(), *halign), ("TWO LINES", 1));
        assert_eq!(*align, Point3::new(50.0, 60.0, 0.0));
        // The triangle repeats its third corner; the fan of a pentagon has three.
        let CadKind::Solid { corners } = &db.entities[5].kind else {
            panic!()
        };
        assert_eq!(corners[2], corners[3]);
        let CadKind::Image { u, v, .. } = &db.entities[9].kind else {
            panic!()
        };
        assert_eq!((u.x, v.y), (10.0, 10.0), "one pixel's step");
    }

    #[test]
    fn generated_shaded_images_are_transparent_and_placed_images_are_not() {
        let mut pic = picture();
        let Some(Primitive::Image { data, .. }) = pic
            .primitives()
            .find(|p| matches!(p, Primitive::Image { .. }))
            .cloned()
        else {
            panic!("the fixture holds an image");
        };
        pic.layer("Hidden").push(Primitive::Image {
            data,
            origin: Point2::new(10.0, 10.0),
            u: Vector2::new(40.0, 0.0),
            v: Vector2::new(0.0, 20.0),
            name: "shaded-0123456789abcdef.png".into(),
            source: std::path::PathBuf::new(),
            generated: true,
        });
        let db = sheet_database(&pic, DxfUnits::Millimeters, 1.0);
        let flags: Vec<(&str, bool)> = db
            .images
            .iter()
            .map(|i| (i.file_name.as_str(), i.transparent))
            .collect();
        assert_eq!(
            flags,
            [("shaded-0123456789abcdef.png", true), ("logo.png", false)]
        );
    }

    #[test]
    fn a_dwg_export_that_cannot_write_its_shaded_image_fails_and_keeps_the_earlier_file() {
        use cw_drawing::enums::{DrawingViewStyleTypes, ViewOrientationTypes};
        use cw_drawing::model::{ModelBody, StaticModel};
        let obb = cw_brep::OrientedBoundingBox3D::create(
            Point3::new(5.0, 3.0, 1.0),
            Vector3::X,
            Vector3::Y,
            10.0,
            6.0,
            2.0,
        )
        .unwrap();
        let body = cw_brep::TemporaryBRepManager::get()
            .create_box(&obb)
            .unwrap();
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(
            StaticModel::new("P")
                .with_body(ModelBody::new("b", "c", body))
                .into_ref(),
            None,
        );
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(cw_drawing::view::DrawingPoint::create(Point2::new(
            150.0, 120.0,
        )));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        d.set_view_style(v, DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        let dir = std::env::temp_dir().join(format!("cw-dwg-shade-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("out.dwg");
        let o = d.create_dwg_export_options(path.to_str()).unwrap();
        let export = |d: &Drawing| {
            d.execute_export_with(
                Some(&cw_drawing::export::DrawingExportOptions::Dwg(o.clone())),
                Some(&DrawingDwgWriter),
            )
        };
        assert!(export(&d).unwrap());
        let pic = d.render_sheet(s).unwrap();
        let (name, _, generated) = image_files(&pic).into_iter().next().unwrap();
        assert!(generated && dir.join(&name).is_file());
        // a folder where the image goes, and an earlier file at the drawing's name
        std::fs::remove_file(dir.join(&name)).unwrap();
        std::fs::create_dir(dir.join(&name)).unwrap();
        std::fs::write(&path, b"earlier").unwrap();
        assert!(export(&d).is_err());
        assert_eq!(std::fs::read(&path).unwrap(), b"earlier");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn placed_images_are_defined_by_their_source_and_copied_under_their_name() {
        // as the reference's layout export: each image definition names the full path the
        // image was inserted from, and the file found there is copied next to the drawing
        // under its own name, a later copy replacing an earlier one of the same name
        let dir = std::env::temp_dir().join(format!("cw-dwg-samename-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        for sub in ["a", "b", "out"] {
            std::fs::create_dir_all(dir.join(sub)).unwrap();
        }
        let png = |v: u8| {
            raster::encode_png(&raster::Raster {
                width: 4,
                height: 2,
                rgba: vec![v; 32],
            })
        };
        let (white, black) = (png(255), png(0));
        // a 251-byte stem: the copied name is at the 255-byte limit and stays as it is
        let long = format!("{}.png", "n".repeat(251));
        for (sub, bytes) in [("a", &white), ("b", &black)] {
            std::fs::write(dir.join(sub).join("logo.png"), bytes).unwrap();
            std::fs::write(dir.join(sub).join(&long), bytes).unwrap();
        }
        let place = |d: &mut Drawing, s, file: &std::path::Path| {
            let mut input = d.create_image_insert_input();
            input.set_image_file_path(Some(file.to_str().unwrap()));
            input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
            assert!(d.insert_image(s, Some(&input)).unwrap());
        };
        let (a, b) = (dir.join("a/logo.png"), dir.join("b/logo.png"));
        let names = |pics: &[SheetPicture]| -> Vec<String> {
            pics.iter()
                .flat_map(image_files)
                .map(|(n, _, _)| n)
                .collect()
        };
        // the whole drawing: one picture per sheet
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let first = d.active_sheet();
        place(&mut d, first, &a);
        let second = d.add_sheet(&SheetInput::default()).unwrap();
        place(&mut d, second, &b);
        let pics = vec![
            d.render_sheet(first).unwrap(),
            d.render_sheet(second).unwrap(),
        ];
        assert_eq!(names(&pics), [a.to_str().unwrap(), b.to_str().unwrap()]);
        let db = drawing_database(&pics, 0, DxfUnits::Millimeters, 1.0);
        let defs: Vec<&str> = db.images.iter().map(|d| d.file_name.as_str()).collect();
        assert_eq!(defs, [a.to_str().unwrap(), b.to_str().unwrap()]);
        let o = d
            .create_dwg_export_options(dir.join("out/out.dwg").to_str())
            .unwrap();
        assert!(
            d.execute_export_with(
                Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                Some(&DrawingDwgWriter),
            )
            .unwrap()
        );
        assert_eq!(std::fs::read(dir.join("out/logo.png")).unwrap(), black);
        assert!(!dir.join("out/logo_1.png").exists());
        // the first sheet alone, as a DXF and as a Simplified DWG: its source is copied
        std::fs::write(dir.join("out/logo.png"), &black).unwrap();
        d.activate_sheet(first).unwrap();
        let x = d
            .create_dxf_export_options(dir.join("out/first.dxf").to_str())
            .unwrap();
        assert!(
            d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
                .unwrap()
        );
        let text = std::fs::read_to_string(dir.join("out/first.dxf"))
            .unwrap()
            .replace("\r\n", "\n");
        assert!(text.contains(&format!("\n{}\n", a.to_str().unwrap())));
        assert_eq!(std::fs::read(dir.join("out/logo.png")).unwrap(), white);
        std::fs::write(dir.join("out/logo.png"), &black).unwrap();
        let mut simple = d
            .create_dwg_export_options(dir.join("out/first.dwg").to_str())
            .unwrap();
        simple.set_format(0).unwrap();
        assert!(
            d.execute_export_with(
                Some(&cw_drawing::export::DrawingExportOptions::Dwg(simple)),
                Some(&DrawingDwgWriter),
            )
            .unwrap()
        );
        assert_eq!(std::fs::read(dir.join("out/logo.png")).unwrap(), white);
        // both on one sheet: both defined by their paths, the later copy in logo.png
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        place(&mut d, s, &a);
        place(&mut d, s, &b);
        place(&mut d, s, &dir.join("a").join(&long));
        place(&mut d, s, &dir.join("b").join(&long));
        let dxf = dir.join("out/sheet.dxf");
        let x = d.create_dxf_export_options(dxf.to_str()).unwrap();
        assert!(
            d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(
                x.clone()
            )))
            .unwrap()
        );
        let text = std::fs::read_to_string(&dxf).unwrap().replace("\r\n", "\n");
        assert!(text.contains(&format!("\n{}\n", a.to_str().unwrap())));
        assert!(text.contains(&format!("\n{}\n", b.to_str().unwrap())));
        assert_eq!(std::fs::read(dir.join("out/logo.png")).unwrap(), black);
        assert_eq!(std::fs::read(dir.join("out").join(&long)).unwrap(), black);
        // a source that can no longer be read is not copied; the export still succeeds
        std::fs::remove_file(&b).unwrap();
        std::fs::write(dir.join("out/logo.png"), b"earlier").unwrap();
        assert!(
            d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
                .unwrap()
        );
        assert_eq!(std::fs::read(dir.join("out/logo.png")).unwrap(), white);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn placed_images_are_copied_before_the_whole_drawing_and_after_a_layout() {
        // a folder where the drawing file goes makes its save fail: the whole-drawing DWG has
        // already copied its placed image, the layout exports (DXF, Simplified DWG) have not
        let dir = std::env::temp_dir().join(format!("cw-dwg-order-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let png = raster::encode_png(&raster::Raster {
            width: 4,
            height: 2,
            rgba: vec![255; 32],
        });
        std::fs::write(dir.join("logo.png"), &png).unwrap();
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        let mut input = d.create_image_insert_input();
        input.set_image_file_path(Some(dir.join("logo.png").to_str().unwrap()));
        input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
        assert!(d.insert_image(s, Some(&input)).unwrap());
        for (sub, format) in [("whole", Some(1)), ("simple", Some(0)), ("dxf", None)] {
            let out = dir.join(sub);
            std::fs::create_dir_all(out.join("drawing.cad")).unwrap();
            let target = out.join("drawing.cad");
            let r = match format {
                Some(f) => {
                    let mut o = d.create_dwg_export_options(target.to_str()).unwrap();
                    o.set_format(f).unwrap();
                    d.execute_export_with(
                        Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                        Some(&DrawingDwgWriter),
                    )
                }
                None => {
                    let x = d.create_dxf_export_options(target.to_str()).unwrap();
                    d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
                }
            };
            assert!(r.is_err(), "{sub}");
            assert_eq!(out.join("logo.png").exists(), sub == "whole", "{sub}");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn each_placed_image_is_copied_in_turn_even_from_the_export_folder() {
        // one picture placed from assets/logo.png, another from out/logo.png itself: the
        // copy from assets replaces out/logo.png, and the copy of out/logo.png onto itself
        // changes nothing, in either order
        for assets_first in [true, false] {
            let dir = std::env::temp_dir().join(format!(
                "cw-dwg-selfcopy-{}-{assets_first}",
                std::process::id()
            ));
            let _ = std::fs::remove_dir_all(&dir);
            for sub in ["assets", "out"] {
                std::fs::create_dir_all(dir.join(sub)).unwrap();
            }
            let png = |v: u8| {
                raster::encode_png(&raster::Raster {
                    width: 4,
                    height: 2,
                    rgba: vec![v; 32],
                })
            };
            let (white, black) = (png(255), png(0));
            let (assets, inside) = (dir.join("assets/logo.png"), dir.join("out/logo.png"));
            let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
            let s = d.active_sheet();
            let order = if assets_first {
                [&assets, &inside]
            } else {
                [&inside, &assets]
            };
            std::fs::write(&assets, &white).unwrap();
            std::fs::write(&inside, &black).unwrap();
            for path in order {
                let mut input = d.create_image_insert_input();
                input.set_image_file_path(Some(path.to_str().unwrap()));
                input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
                assert!(d.insert_image(s, Some(&input)).unwrap());
            }
            let x = d
                .create_dxf_export_options(dir.join("out/sheet.dxf").to_str())
                .unwrap();
            assert!(
                d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
                    .unwrap()
            );
            assert_eq!(std::fs::read(&inside).unwrap(), white, "{assets_first}");
            std::fs::write(&inside, &black).unwrap();
            let mut o = d
                .create_dwg_export_options(dir.join("out/sheet.dwg").to_str())
                .unwrap();
            o.set_format(0).unwrap();
            assert!(
                d.execute_export_with(
                    Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                    Some(&DrawingDwgWriter),
                )
                .unwrap()
            );
            assert_eq!(std::fs::read(&inside).unwrap(), white, "{assets_first}");
            let _ = std::fs::remove_dir_all(&dir);
        }
    }

    #[test]
    fn an_image_copy_leaves_its_own_source_and_the_target_s_settings_alone() {
        // out/logo.png is a hard link to the placed source: the copy is refused, so the
        // image survives. In a second folder an existing out/logo.png keeps its own
        // permissions and takes the source's modified time.
        use std::os::unix::fs::PermissionsExt as _;
        let dir = std::env::temp_dir().join(format!("cw-dwg-hard-{}", std::process::id()));
        let png = raster::encode_png(&raster::Raster {
            width: 4,
            height: 2,
            rgba: vec![255; 32],
        });
        let old = std::time::SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(1_000_000_000);
        for format in [None, Some(0), Some(1)] {
            for hard in [true, false] {
                let _ = std::fs::remove_dir_all(&dir);
                std::fs::create_dir_all(dir.join("assets")).unwrap();
                std::fs::create_dir_all(dir.join("out")).unwrap();
                let src = dir.join("assets/logo.png");
                std::fs::write(&src, &png).unwrap();
                std::fs::File::options()
                    .write(true)
                    .open(&src)
                    .unwrap()
                    .set_modified(old)
                    .unwrap();
                let target = dir.join("out/logo.png");
                if hard {
                    std::fs::hard_link(&src, &target).unwrap();
                } else {
                    std::fs::write(&target, b"other").unwrap();
                    std::fs::set_permissions(&target, std::fs::Permissions::from_mode(0o600))
                        .unwrap();
                }
                let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
                let s = d.active_sheet();
                let mut input = d.create_image_insert_input();
                input.set_image_file_path(Some(src.to_str().unwrap()));
                input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
                assert!(d.insert_image(s, Some(&input)).unwrap());
                let ok = match format {
                    Some(f) => {
                        let mut o = d
                            .create_dwg_export_options(dir.join("out/sheet.dwg").to_str())
                            .unwrap();
                        o.set_format(f).unwrap();
                        d.execute_export_with(
                            Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                            Some(&DrawingDwgWriter),
                        )
                    }
                    None => {
                        let x = d
                            .create_dxf_export_options(dir.join("out/sheet.dxf").to_str())
                            .unwrap();
                        d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
                    }
                };
                assert!(ok.unwrap(), "{format:?} {hard}");
                assert_eq!(std::fs::read(&src).unwrap(), png, "{format:?} {hard}");
                assert_eq!(std::fs::read(&target).unwrap(), png, "{format:?} {hard}");
                let m = std::fs::metadata(&target).unwrap();
                assert_eq!(m.modified().unwrap(), old, "{format:?} {hard}");
                if !hard {
                    assert_eq!(m.permissions().mode() & 0o777, 0o600, "{format:?}");
                }
            }
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_read_only_image_s_copy_is_read_only_and_not_overwritten() {
        use std::os::unix::fs::PermissionsExt as _;
        let dir = std::env::temp_dir().join(format!("cw-dwg-ro-{}", std::process::id()));
        let png = |v: u8| {
            raster::encode_png(&raster::Raster {
                width: 4,
                height: 2,
                rgba: vec![v; 32],
            })
        };
        let (white, black) = (png(255), png(0));
        let export = |d: &Drawing, format: Option<i32>, out: &std::path::Path| match format {
            Some(f) => {
                let mut o = d
                    .create_dwg_export_options(out.join("sheet.dwg").to_str())
                    .unwrap();
                o.set_format(f).unwrap();
                d.execute_export_with(
                    Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                    Some(&DrawingDwgWriter),
                )
            }
            None => {
                let x = d
                    .create_dxf_export_options(out.join("sheet.dxf").to_str())
                    .unwrap();
                d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
            }
        };
        let drawing = |path: &std::path::Path| {
            let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
            let s = d.active_sheet();
            let mut input = d.create_image_insert_input();
            input.set_image_file_path(Some(path.to_str().unwrap()));
            input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
            assert!(d.insert_image(s, Some(&input)).unwrap());
            d
        };
        for format in [None, Some(0), Some(1)] {
            let _ = std::fs::remove_dir_all(&dir);
            for sub in ["a", "b", "out"] {
                std::fs::create_dir_all(dir.join(sub)).unwrap();
            }
            std::fs::write(dir.join("a/logo.png"), &white).unwrap();
            std::fs::set_permissions(
                dir.join("a/logo.png"),
                std::fs::Permissions::from_mode(0o444),
            )
            .unwrap();
            std::fs::write(dir.join("b/logo.png"), &black).unwrap();
            let out = dir.join("out");
            assert!(export(&drawing(&dir.join("a/logo.png")), format, &out).unwrap());
            let m = std::fs::metadata(out.join("logo.png")).unwrap();
            assert!(m.permissions().readonly(), "{format:?}");
            assert!(export(&drawing(&dir.join("b/logo.png")), format, &out).unwrap());
            assert_eq!(
                std::fs::read(out.join("logo.png")).unwrap(),
                white,
                "{format:?}"
            );
            std::fs::set_permissions(out.join("logo.png"), std::fs::Permissions::from_mode(0o644))
                .unwrap();
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn placed_images_are_copied_and_listed_in_dictionary_key_order() {
        // z.png is placed before a.png and both copies go through links to one file: the
        // dictionary walks a before z, so z is copied last and holds the shared file
        let dir = std::env::temp_dir().join(format!("cw-dwg-keyorder-{}", std::process::id()));
        let png = |v: u8| {
            raster::encode_png(&raster::Raster {
                width: 4,
                height: 2,
                rgba: vec![v; 32],
            })
        };
        let (white, black) = (png(255), png(0));
        for format in [None, Some(0), Some(1)] {
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(dir.join("assets")).unwrap();
            std::fs::create_dir_all(dir.join("out")).unwrap();
            std::fs::write(dir.join("assets/z.png"), &white).unwrap();
            std::fs::write(dir.join("assets/a.png"), &black).unwrap();
            std::fs::write(dir.join("shared.png"), b"").unwrap();
            for n in ["z.png", "a.png"] {
                std::os::unix::fs::symlink(dir.join("shared.png"), dir.join("out").join(n))
                    .unwrap();
            }
            let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
            let s = d.active_sheet();
            for (n, x) in [("z.png", 50.0), ("a.png", 150.0)] {
                let mut input = d.create_image_insert_input();
                input.set_image_file_path(Some(dir.join("assets").join(n).to_str().unwrap()));
                input.set_position(Some(Point2::new(x, 50.0))).unwrap();
                assert!(d.insert_image(s, Some(&input)).unwrap());
            }
            let file = dir.join(if format.is_some() {
                "out/sheet.dwg"
            } else {
                "out/sheet.dxf"
            });
            let ok = match format {
                Some(f) => {
                    let mut o = d.create_dwg_export_options(file.to_str()).unwrap();
                    o.set_format(f).unwrap();
                    d.execute_export_with(
                        Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                        Some(&DrawingDwgWriter),
                    )
                }
                None => {
                    let x = d.create_dxf_export_options(file.to_str()).unwrap();
                    d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
                }
            };
            assert!(ok.unwrap(), "{format:?}");
            assert_eq!(
                std::fs::read(dir.join("shared.png")).unwrap(),
                white,
                "{format:?}"
            );
            if format.is_none() {
                // the image dictionary lists a before z
                let text = std::fs::read_to_string(&file)
                    .unwrap()
                    .replace("\r\n", "\n");
                let a = text.find("\n  3\na\n").expect("key a");
                let z = text.find("\n  3\nz\n").expect("key z");
                assert!(a < z);
                // and so does the layout dictionary: Layout1 before Model
                let l = text.find("\n  3\nLayout1\n").expect("key Layout1");
                let m = text.find("\n  3\nModel\n").expect("key Model");
                assert!(l < m);
            }
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_fresh_image_copy_is_written_whatever_the_file_creation_mask() {
        // run again in a child whose umask strips every write bit: the copy creates its file
        // read-only and must still fill it
        const NAME: &str = "formats::drawing_cad::tests::a_fresh_image_copy_is_written_whatever_the_file_creation_mask";
        let png = raster::encode_png(&raster::Raster {
            width: 4,
            height: 2,
            rgba: vec![255; 32],
        });
        if let Some(dir) = std::env::var_os("CW_TEST_UMASK_DIR") {
            let dir = std::path::PathBuf::from(dir);
            for (sub, format) in [
                ("dxf", None),
                ("simple", Some(0)),
                ("whole", Some(1)),
                ("dxf-link", None),
                ("simple-link", Some(0)),
                ("whole-link", Some(1)),
            ] {
                let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
                let s = d.active_sheet();
                let mut input = d.create_image_insert_input();
                input.set_image_file_path(Some(dir.join("logo.png").to_str().unwrap()));
                input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
                assert!(d.insert_image(s, Some(&input)).unwrap());
                let out = dir.join(sub);
                let ok = match format {
                    Some(f) => {
                        let mut o = d
                            .create_dwg_export_options(out.join("sheet.dwg").to_str())
                            .unwrap();
                        o.set_format(f).unwrap();
                        d.execute_export_with(
                            Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                            Some(&DrawingDwgWriter),
                        )
                    }
                    None => {
                        let x = d
                            .create_dxf_export_options(out.join("sheet.dxf").to_str())
                            .unwrap();
                        d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
                    }
                };
                assert!(ok.unwrap(), "{sub}");
            }
            return;
        }
        use std::os::unix::fs::PermissionsExt as _;
        let dir = std::env::temp_dir().join(format!("cw-dwg-umask-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        // the -link folders hold a dangling link at the image's name
        const SUBS: [&str; 6] = [
            "dxf",
            "simple",
            "whole",
            "dxf-link",
            "simple-link",
            "whole-link",
        ];
        for sub in SUBS {
            std::fs::create_dir_all(dir.join(sub)).unwrap();
            if sub.ends_with("-link") {
                std::os::unix::fs::symlink(
                    dir.join(format!("{sub}-missing.png")),
                    dir.join(sub).join("logo.png"),
                )
                .unwrap();
            }
        }
        std::fs::write(dir.join("logo.png"), &png).unwrap();
        let status = std::process::Command::new("sh")
            .arg("-c")
            .arg("umask 0222 && exec \"$0\" --exact \"$1\" --test-threads 1")
            .arg(std::env::current_exe().unwrap())
            .arg(NAME)
            .env("CW_TEST_UMASK_DIR", &dir)
            .status()
            .unwrap();
        assert!(status.success());
        for sub in SUBS {
            let copy = dir.join(sub).join("logo.png");
            assert_eq!(std::fs::read(&copy).unwrap(), png, "{sub}");
            assert!(
                std::fs::metadata(&copy).unwrap().permissions().readonly(),
                "{sub}"
            );
            if sub.ends_with("-link") {
                // the link stays a link: its own target took the image
                assert!(
                    std::fs::symlink_metadata(&copy)
                        .unwrap()
                        .file_type()
                        .is_symlink(),
                    "{sub}"
                );
                let missing = dir.join(format!("{sub}-missing.png"));
                assert_eq!(std::fs::read(&missing).unwrap(), png, "{sub}");
                let _ = std::fs::set_permissions(&missing, std::fs::Permissions::from_mode(0o644));
            }
            for e in std::fs::read_dir(dir.join(sub)).unwrap() {
                let _ = std::fs::set_permissions(
                    e.unwrap().path(),
                    std::fs::Permissions::from_mode(0o644),
                );
            }
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// An image placed by a relative path from a working folder whose name is not valid
    /// UTF-8 (it ends in byte 0xFF) is copied by every export, also after the drawing is
    /// saved and opened again: the recorded source path keeps the folder's bytes. Reruns
    /// this test in a child process started in that folder.
    #[test]
    fn an_image_placed_from_a_non_utf8_folder_is_copied() {
        const NAME: &str =
            "formats::drawing_cad::tests::an_image_placed_from_a_non_utf8_folder_is_copied";
        let png = raster::encode_png(&raster::Raster {
            width: 4,
            height: 2,
            rgba: vec![7; 32],
        });
        if let Some(out) = std::env::var_os("CW_TEST_NONUTF8_OUT") {
            let out = std::path::PathBuf::from(out);
            let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
            let s = d.active_sheet();
            let mut input = d.create_image_insert_input();
            input.set_image_file_path(Some("logo.png"));
            input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
            assert!(d.insert_image(s, Some(&input)).unwrap());
            let bytes = d
                .to_bytes(cw_drawing::persistence::FileKind::Drawing)
                .unwrap();
            let reopened = Drawing::from_bytes(&bytes).unwrap().0;
            for (tag, d) in [("new", &d), ("reopened", &reopened)] {
                for (sub, format) in [("dxf", None), ("simple", Some(0)), ("whole", Some(1))] {
                    let dir = out.join(format!("{tag}-{sub}"));
                    std::fs::create_dir_all(&dir).unwrap();
                    let ok = match format {
                        Some(f) => {
                            let mut o = d
                                .create_dwg_export_options(dir.join("sheet.dwg").to_str())
                                .unwrap();
                            o.set_format(f).unwrap();
                            d.execute_export_with(
                                Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                                Some(&DrawingDwgWriter),
                            )
                        }
                        None => {
                            let x = d
                                .create_dxf_export_options(dir.join("sheet.dxf").to_str())
                                .unwrap();
                            d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(
                                x,
                            )))
                        }
                    };
                    assert!(ok.unwrap(), "{tag} {sub}");
                }
            }
            return;
        }
        use std::os::unix::ffi::OsStrExt as _;
        let root = std::env::temp_dir().join(format!("cw-dwg-nonutf8-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let assets = root.join(std::ffi::OsStr::from_bytes(b"assets\xff"));
        std::fs::create_dir_all(&assets).unwrap();
        std::fs::write(assets.join("logo.png"), &png).unwrap();
        let out = root.join("out");
        let status = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", NAME, "--test-threads", "1"])
            .current_dir(&assets)
            .env("CW_TEST_NONUTF8_OUT", &out)
            .status()
            .unwrap();
        assert!(status.success());
        for tag in ["new", "reopened"] {
            for sub in ["dxf", "simple", "whole"] {
                let copy = out.join(format!("{tag}-{sub}")).join("logo.png");
                assert_eq!(
                    std::fs::read(&copy).ok().as_deref(),
                    Some(png.as_slice()),
                    "{tag} {sub}"
                );
            }
        }
        let _ = std::fs::remove_dir_all(&root);
    }

    /// Two placed images whose source paths differ in their bytes but read alike as text
    /// (`assets` + byte 0xFF, and `assets` + U+FFFD) stay two image definitions, and each
    /// export copies from each one's own source: with the first source deleted, the second
    /// is still copied. Reruns this test in a child process started in the 0xFF folder.
    #[test]
    fn sources_that_read_alike_as_text_stay_two_definitions() {
        const NAME: &str =
            "formats::drawing_cad::tests::sources_that_read_alike_as_text_stay_two_definitions";
        let first = raster::encode_png(&raster::Raster {
            width: 4,
            height: 2,
            rgba: vec![3; 32],
        });
        let second = raster::encode_png(&raster::Raster {
            width: 2,
            height: 4,
            rgba: vec![5; 32],
        });
        if let (Some(out), Some(other)) = (
            std::env::var_os("CW_TEST_ALIKE_OUT"),
            std::env::var_os("CW_TEST_ALIKE_OTHER"),
        ) {
            let out = std::path::PathBuf::from(out);
            let other = std::path::PathBuf::from(other);
            let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
            let s = d.active_sheet();
            for (path, at) in [(other.to_str().unwrap(), 50.0), ("logo.png", 120.0)] {
                let mut input = d.create_image_insert_input();
                input.set_image_file_path(Some(path));
                input.set_position(Some(Point2::new(at, 50.0))).unwrap();
                assert!(d.insert_image(s, Some(&input)).unwrap());
            }
            std::fs::remove_file(&other).unwrap();
            for (sub, format) in [("dxf", None), ("simple", Some(0)), ("whole", Some(1))] {
                let dir = out.join(sub);
                std::fs::create_dir_all(&dir).unwrap();
                let ok = match format {
                    Some(f) => {
                        let mut o = d
                            .create_dwg_export_options(dir.join("sheet.dwg").to_str())
                            .unwrap();
                        o.set_format(f).unwrap();
                        d.execute_export_with(
                            Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                            Some(&DrawingDwgWriter),
                        )
                    }
                    None => {
                        let x = d
                            .create_dxf_export_options(dir.join("sheet.dxf").to_str())
                            .unwrap();
                        d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
                    }
                };
                assert!(ok.unwrap(), "{sub}");
            }
            return;
        }
        use std::os::unix::ffi::OsStrExt as _;
        let root = std::env::temp_dir().join(format!("cw-dwg-alike-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();
        // spelled as the child's working folder will report it, so the two sources' paths
        // differ only in the folder's last byte
        let root = std::fs::canonicalize(&root).unwrap();
        let raw = root.join(std::ffi::OsStr::from_bytes(b"assets\xff"));
        let text = root.join("assets\u{fffd}");
        std::fs::create_dir_all(&raw).unwrap();
        std::fs::create_dir_all(&text).unwrap();
        std::fs::write(text.join("logo.png"), &first).unwrap();
        std::fs::write(raw.join("logo.png"), &second).unwrap();
        let out = root.join("out");
        let status = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", NAME, "--test-threads", "1"])
            .current_dir(&raw)
            .env("CW_TEST_ALIKE_OUT", &out)
            .env("CW_TEST_ALIKE_OTHER", text.join("logo.png"))
            .status()
            .unwrap();
        assert!(status.success());
        for sub in ["dxf", "simple", "whole"] {
            assert_eq!(
                std::fs::read(out.join(sub).join("logo.png"))
                    .ok()
                    .as_deref(),
                Some(second.as_slice()),
                "{sub}"
            );
        }
        let dxf = std::fs::read_to_string(out.join("dxf").join("sheet.dxf"))
            .unwrap()
            .replace("\r\n", "\n");
        assert_eq!(dxf.matches("  0\nIMAGEDEF\n").count(), 2);
        assert_eq!(dxf.matches("  0\nIMAGE\n").count(), 2);
        let _ = std::fs::remove_dir_all(&root);
    }

    /// A newline in an image's folder is written as DXF writes control characters in a
    /// DXF string (`^J`), so the file still reads as pairs and the image definition's path
    /// reads back whole; `^` itself is written `^ `.
    #[test]
    fn a_control_character_in_an_image_path_is_escaped_in_dxf() {
        let png = raster::encode_png(&raster::Raster {
            width: 4,
            height: 2,
            rgba: vec![9; 32],
        });
        let root = std::env::temp_dir().join(format!("cw-dxf-ctl-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let assets = root.join("assets\n2026^x");
        std::fs::create_dir_all(&assets).unwrap();
        let source = assets.join("logo.png");
        std::fs::write(&source, &png).unwrap();
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        let mut input = d.create_image_insert_input();
        input.set_image_file_path(Some(source.to_str().unwrap()));
        input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
        assert!(d.insert_image(s, Some(&input)).unwrap());
        let out = root.join("out");
        std::fs::create_dir_all(&out).unwrap();
        let x = d
            .create_dxf_export_options(out.join("sheet.dxf").to_str())
            .unwrap();
        assert!(
            d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
                .unwrap()
        );
        let text = std::fs::read_to_string(out.join("sheet.dxf"))
            .unwrap()
            .replace("\r\n", "\n");
        assert!(text.contains("assets^J2026^ x"), "the path is escaped");
        let pairs = crate::formats::dxf::parse_pairs(text.as_bytes()).unwrap();
        let at = pairs
            .iter()
            .position(|p| p.code == 0 && p.value == "IMAGEDEF")
            .unwrap();
        let path = pairs[at..].iter().find(|p| p.code == 1).unwrap();
        assert_eq!(path.value, source.to_str().unwrap());
        assert_eq!(std::fs::read(out.join("logo.png")).unwrap(), png);
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn a_link_at_an_image_file_has_its_own_file_rewritten() {
        // out/logo.png links to shared.png: each export's overwriting copy writes through
        // the link, so shared.png takes the placed image and the link stays a link
        let dir = std::env::temp_dir().join(format!("cw-dwg-link-{}", std::process::id()));
        let png = |v: u8| {
            raster::encode_png(&raster::Raster {
                width: 4,
                height: 2,
                rgba: vec![v; 32],
            })
        };
        let (white, black) = (png(255), png(0));
        for format in [None, Some(0), Some(1)] {
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(dir.join("assets")).unwrap();
            std::fs::create_dir_all(dir.join("out")).unwrap();
            std::fs::write(dir.join("assets/logo.png"), &white).unwrap();
            std::fs::write(dir.join("shared.png"), &black).unwrap();
            std::os::unix::fs::symlink(dir.join("shared.png"), dir.join("out/logo.png")).unwrap();
            let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
            let s = d.active_sheet();
            let mut input = d.create_image_insert_input();
            input.set_image_file_path(Some(dir.join("assets/logo.png").to_str().unwrap()));
            input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
            assert!(d.insert_image(s, Some(&input)).unwrap());
            let ok = match format {
                Some(f) => {
                    let mut o = d
                        .create_dwg_export_options(dir.join("out/sheet.dwg").to_str())
                        .unwrap();
                    o.set_format(f).unwrap();
                    d.execute_export_with(
                        Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                        Some(&DrawingDwgWriter),
                    )
                }
                None => {
                    let x = d
                        .create_dxf_export_options(dir.join("out/sheet.dxf").to_str())
                        .unwrap();
                    d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)))
                }
            };
            assert!(ok.unwrap(), "{format:?}");
            assert_eq!(
                std::fs::read(dir.join("shared.png")).unwrap(),
                white,
                "{format:?}"
            );
            assert!(
                std::fs::symlink_metadata(dir.join("out/logo.png"))
                    .unwrap()
                    .file_type()
                    .is_symlink(),
                "{format:?}"
            );
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_pipe_at_an_image_source_is_not_read() {
        let dir = std::env::temp_dir().join(format!("cw-dwg-srcfifo-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("out")).unwrap();
        let png = raster::encode_png(&raster::Raster {
            width: 4,
            height: 2,
            rgba: vec![255; 32],
        });
        let source = dir.join("logo.png");
        std::fs::write(&source, &png).unwrap();
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        let mut input = d.create_image_insert_input();
        input.set_image_file_path(Some(source.to_str().unwrap()));
        input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
        assert!(d.insert_image(s, Some(&input)).unwrap());
        // the source becomes a pipe with no writer
        std::fs::remove_file(&source).unwrap();
        let made = std::process::Command::new("mkfifo")
            .arg(&source)
            .status()
            .unwrap();
        assert!(made.success());
        let (tx, rx) = std::sync::mpsc::channel();
        let out = dir.join("out");
        std::thread::spawn(move || {
            let mut r = Vec::new();
            let x = d
                .create_dxf_export_options(out.join("sheet.dxf").to_str())
                .unwrap();
            r.push(d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x))));
            for f in [0, 1] {
                let mut o = d
                    .create_dwg_export_options(out.join(format!("sheet{f}.dwg")).to_str())
                    .unwrap();
                o.set_format(f).unwrap();
                r.push(d.execute_export_with(
                    Some(&cw_drawing::export::DrawingExportOptions::Dwg(o)),
                    Some(&DrawingDwgWriter),
                ));
            }
            let _ = tx.send(r.into_iter().map(|x| x.is_ok()).collect::<Vec<_>>());
        });
        let ok = rx
            .recv_timeout(std::time::Duration::from_secs(20))
            .expect("the export hung on the pipe");
        assert_eq!(ok, [true, true, true]);
        assert!(!dir.join("out/logo.png").exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_pipe_at_an_image_file_does_not_hang_the_export() {
        let dir = std::env::temp_dir().join(format!("cw-dwg-fifo-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("out")).unwrap();
        let png = raster::encode_png(&raster::Raster {
            width: 4,
            height: 2,
            rgba: vec![255; 32],
        });
        std::fs::write(dir.join("logo.png"), &png).unwrap();
        let fifo = dir.join("out/logo.png");
        let made = std::process::Command::new("mkfifo")
            .arg(&fifo)
            .status()
            .unwrap();
        assert!(made.success());
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        let mut input = d.create_image_insert_input();
        input.set_image_file_path(Some(dir.join("logo.png").to_str().unwrap()));
        input.set_position(Some(Point2::new(50.0, 50.0))).unwrap();
        assert!(d.insert_image(s, Some(&input)).unwrap());
        let x = d
            .create_dxf_export_options(dir.join("out/sheet.dxf").to_str())
            .unwrap();
        // run on a thread so a hang fails the test instead of stalling it
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let r = d.execute_export(Some(&cw_drawing::export::DrawingExportOptions::Dxf(x)));
            let _ = tx.send(r.map_err(|e| e.to_string()));
        });
        let r = rx
            .recv_timeout(std::time::Duration::from_secs(20))
            .expect("the export hung on the pipe");
        assert_eq!(r, Ok(true));
        // the pipe is left in place, not opened
        use std::os::unix::fs::FileTypeExt as _;
        assert!(
            std::fs::symlink_metadata(&fifo)
                .unwrap()
                .file_type()
                .is_fifo()
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn asme_sheets_are_in_inches() {
        let db = sheet_database(&picture(), DxfUnits::Inches, 1.0);
        assert_eq!((db.insunits, db.measurement), (1, 0));
        let CadKind::Line { end, .. } = &db.entities[0].kind else {
            panic!()
        };
        assert!((end.x - 1.0).abs() < 1e-12);
        assert!(
            (db.linetypes[0].pattern[0] - dash_pattern_mm(LineTypes::Hidden2)[0] / 25.4).abs()
                < 1e-12
        );
    }

    #[test]
    fn whole_drawings_become_layouts() {
        let mut second = picture();
        second.name = "Details".into();
        second.width = 297.0;
        second.height = 210.0;
        // A layer only the second sheet strokes takes that stroke's style.
        second.layers[2].primitives.push(Primitive::Shape {
            geometry: ViewGeometry::Line {
                start: Point2::new(0.0, 0.0),
                end: Point2::new(1.0, 0.0),
            },
            stroke: Stroke {
                width: 0.7,
                color: color(200, 0, 0),
                line_type: LineTypes::Center2,
                dash_scale: 1.0,
            },
        });
        let mut first = picture();
        first.layers[2].primitives.clear();
        let db = drawing_database(&[first, second], 1, DxfUnits::Inches, 1.0);
        assert!(db.entities.is_empty());
        let names: Vec<&str> = db.layouts.iter().map(|l| l.name.as_str()).collect();
        assert_eq!(names, ["Sheet1", "Details"]);
        assert_eq!(db.active_layout, 1);
        assert!((db.layouts[1].paper[0] - 297.0 / 25.4).abs() < 1e-12);
        assert_eq!(db.layouts[0].entities.len(), 10);
        assert_eq!(db.layouts[1].entities.len(), 11);
        assert_eq!(
            db.images.len(),
            1,
            "one definition for the file both sheets show"
        );
        let centers = &db.layers[db.find_layer("Smart Centers").unwrap()];
        assert_eq!(centers.true_color, Some([200, 0, 0]));
        assert_eq!(centers.line_weight, 70);
        assert!(write_dwg(&db, DRAWING_DWG_VERSION).is_ok());
    }

    #[test]
    fn drawings_export_as_dwg_through_the_export_manager() {
        let dir = std::env::temp_dir().join(format!("cw-drawing-dwg-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let first = d.active_sheet();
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
        let path = dir.join("out.dwg");
        let mut o = d.create_dwg_export_options(path.to_str()).unwrap();
        // The default flavour: the whole drawing.
        assert_eq!(o.format(), DWGFormats::AutoCad);
        let run = |o: &DwgExportOptions| {
            d.execute_export_with(
                Some(&cw_drawing::export::DrawingExportOptions::Dwg(o.clone())),
                Some(&DrawingDwgWriter),
            )
            .unwrap()
        };
        assert!(run(&o));
        let whole = std::fs::read(&path).unwrap();
        assert!(whole.starts_with(b"AC1032"));
        if let Some(out) = std::env::var_os("CW_DWG_SAMPLE_DIR") {
            std::fs::write(std::path::Path::new(&out).join("drawing_whole.dwg"), &whole).unwrap();
        }
        o.set_format(0).unwrap();
        assert!(run(&o));
        let bytes = std::fs::read(&path).unwrap();
        assert_ne!(bytes, whole);
        // the simplified drawing is a 2013 file
        assert!(bytes.starts_with(b"AC1027"));
        assert!(crate::formats::dwg_read::read_dwg(&bytes).is_ok());
        if let Some(out) = std::env::var_os("CW_DWG_SAMPLE_DIR") {
            std::fs::write(
                std::path::Path::new(&out).join("drawing_export.dwg"),
                &bytes,
            )
            .unwrap();
            let db = sheet_database(&picture(), DxfUnits::Millimeters, 0.5);
            let sheet = write_dwg(&db, DRAWING_DWG_VERSION).unwrap();
            std::fs::write(std::path::Path::new(&out).join("drawing_sheet.dwg"), sheet).unwrap();
        }
        // Nothing but the file is left behind.
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
