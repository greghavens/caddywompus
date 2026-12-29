//! Drawing and template ZIP archives carrying a DWG or DWT document.
//! The embedded database survives alongside the editable sheet geometry.

use super::cad::{CadKind, from_ocs};
use super::dwg_read::{DwgDocument, Space, read_dwg};
use crate::error::{FileErrorCode, Result, TranslatorError};
use cw_drawing::drawing::{Drawing, SheetInput};
use cw_drawing::enums::{DrawingStandardTypes, DrawingUnitTypes};
use cw_drawing::error::DrawingResult;
use cw_drawing::persistence::FileKind;
use cw_drawing::sketch::SketchOwner;
use cw_drawing::view::DrawingPoint;
use cw_math::{Point2, Point3, Vector3};
use std::collections::BTreeMap;

/// Imported sheet content and the underlying objects, including custom classes.
#[derive(Debug)]
pub struct ImportedDrawing {
    /// Editable curves and text in paper space.
    pub drawing: Drawing,
    /// Drawing or template according to the document member.
    pub kind: FileKind,
    /// Complete object records, including entities without editable equivalents.
    pub database: DwgDocument,
}

/// Open the document member of a drawing or template archive.
///
/// # Errors
/// A damaged archive, absent document, unsupported database or invalid layout.
pub fn read_drawing_archive(bytes: &[u8]) -> Result<ImportedDrawing> {
    let invalid = || TranslatorError::file(FileErrorCode::InvalidFile, "invalid drawing archive");
    let archive = cw_zip::ZipArchive::new(bytes).map_err(|_| invalid())?;
    let (item, kind) = match (
        archive.by_name("Document1.dwg"),
        archive.by_name("Document1.dwt"),
    ) {
        (Some(e), None) => (e, FileKind::Drawing),
        (None, Some(e)) => (e, FileKind::Template),
        _ => return Err(invalid()),
    };
    if item.size() > 512 << 20 {
        return Err(invalid());
    }
    let database = read_dwg(&archive.read(item).map_err(|_| invalid())?)?;
    let drawing = database
        .to_drawing()
        .map_err(|e| TranslatorError::failed(e.to_string()))?;
    Ok(ImportedDrawing {
        drawing,
        kind,
        database,
    })
}

impl DwgDocument {
    /// Materialise paper-space tabs in the drawing model. Geometry with
    /// no paper-space representation stays in the database.
    ///
    /// # Errors
    /// Invalid sheet dimensions, names or sketch geometry.
    pub fn to_drawing(&self) -> DrawingResult<Drawing> {
        let layouts = self.layouts();
        let inches = layouts.first().is_some_and(|l| l.scale < 1.);
        let mut drawing = if inches {
            Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch)
        } else {
            Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter)
        };
        // Begin with a bare sheet: the border and title are drawing objects.
        drawing.delete_sheet(drawing.active_sheet())?;
        let mut active = drawing.active_sheet();
        let mut sheets = BTreeMap::new();
        let mut current_scale = 1.;
        let unit = drawing.units().mm_per_unit();
        for (i, layout) in layouts.iter().enumerate() {
            let id = if i == 0 {
                drawing.set_sheet_name(active, &layout.name)?;
                active
            } else {
                drawing.add_sheet(&SheetInput {
                    name: layout.name.clone(),
                })?
            };
            let mut size = drawing.sheet_custom_size(id)?;
            size.set_width(layout.paper_mm[0] / unit)?;
            size.set_height(layout.paper_mm[1] / unit)?;
            drawing.set_sheet_custom_size(id, &size)?;
            let factor = 1. / (layout.scale * unit);
            sheets.insert(layout.block, (id, factor));
            if layout.active || i == 0 {
                active = id;
                current_scale = factor;
            }
        }
        drawing.activate_sheet(active)?;
        let blocks: Vec<_> = self.block_handles().collect();
        let mut symbols = BTreeMap::new();
        let mut sketches = BTreeMap::new();
        let mut placements = Vec::new();
        for &key in self.objects.keys() {
            let Some(e) = self.entity(key) else { continue };
            if e.invisible {
                continue;
            }
            let (id, factor) = match e.space {
                Space::Paper => (active, current_scale),
                Space::Block(block) => match sheets.get(&block) {
                    Some(&pair) => pair,
                    None => {
                        if !is_curve(&e.kind) {
                            continue;
                        }
                        let Some(base) = self.block_base(block) else {
                            continue;
                        };
                        let name = self.objects[&block].symbol_name().unwrap_or_default();
                        if name.is_empty() || name.starts_with('*') {
                            continue;
                        }
                        if let std::collections::btree_map::Entry::Vacant(entry) =
                            symbols.entry(block)
                        {
                            let Ok(symbol) = drawing.add_sketch_symbol(&name) else {
                                continue;
                            };
                            entry.insert((symbol, base));
                        }
                        let owner = SketchOwner::Symbol(name);
                        curve(&mut drawing, &owner, current_scale, e.kind)?;
                        continue;
                    }
                },
                Space::Model if layouts.is_empty() => (active, 1.),
                Space::Model => continue,
            };
            if let CadKind::Insert {
                block,
                position,
                scale,
                rotation,
                normal,
            } = e.kind
            {
                if scale == [1.; 3]
                    && rotation == 0.
                    && normal == Vector3::Z
                    && let Some(&handle) = blocks.get(block)
                {
                    placements.push((id, handle, position, factor));
                }
                continue;
            }
            if let CadKind::Text {
                position,
                text,
                height,
                ..
            } = e.kind
            {
                if !text.is_empty() && height > 0. {
                    let mut input = drawing.create_text_input();
                    input.text_value.append_text(&text);
                    input.text_style.set_height(height * factor)?;
                    input.placement_point = Some(DrawingPoint::create(Point2::new(
                        position.x * factor,
                        (position.y + height) * factor,
                    )));
                    drawing.add_text(id, &input)?;
                }
                continue;
            }
            if !is_curve(&e.kind) {
                continue;
            }
            let owner = match sketches.entry((id, e.layer)) {
                std::collections::btree_map::Entry::Occupied(entry) => entry.into_mut(),
                std::collections::btree_map::Entry::Vacant(entry) => {
                    let name = self
                        .objects
                        .get(&e.layer)
                        .and_then(|o| o.symbol_name())
                        .unwrap_or_default();
                    entry.insert(SketchOwner::Sketch(id, drawing.add_sketch(id, &name)?))
                }
            };
            curve(&mut drawing, owner, factor, e.kind)?;
        }
        for (sheet, handle, position, factor) in placements {
            if let Some((name, base)) = symbols.get(&handle) {
                let v = position - *base;
                drawing.insert_sketch_symbol(
                    sheet,
                    name,
                    Point2::new(v.x * factor, v.y * factor),
                )?;
            }
        }
        Ok(drawing)
    }
}

fn is_curve(k: &CadKind) -> bool {
    match k {
        CadKind::Line { .. }
        | CadKind::Circle { .. }
        | CadKind::Arc { .. }
        | CadKind::LwPolyline { .. }
        | CadKind::Polyline3d { .. }
        | CadKind::Spline { .. } => true,
        CadKind::Ellipse { start, end, .. } => (end - start).abs() >= std::f64::consts::TAU - 1e-9,
        _ => false,
    }
}

fn curve(d: &mut Drawing, owner: &SketchOwner, scale: f64, kind: CadKind) -> DrawingResult<()> {
    let xy = |p: Point3| Point2::new(p.x * scale, p.y * scale);
    match kind {
        CadKind::Line { start, end } => d.add_sketch_lines(owner, &[xy(start), xy(end)])?,
        CadKind::Circle {
            center,
            radius,
            normal,
        } => d.add_sketch_circle(owner, xy(from_ocs(center, normal)), radius * scale)?,
        CadKind::Arc {
            center,
            radius,
            normal,
            start_angle,
            end_angle,
        } => {
            let at = |a: f64| {
                xy(from_ocs(
                    center + Vector3::new(radius * a.cos(), radius * a.sin(), 0.),
                    normal,
                ))
            };
            let sweep = (end_angle - start_angle).rem_euclid(std::f64::consts::TAU);
            if sweep > 0. {
                d.add_sketch_arc(
                    owner,
                    at(start_angle),
                    at(start_angle + sweep / 2.),
                    at(end_angle),
                )?;
            }
        }
        CadKind::Ellipse {
            center,
            major_axis,
            normal,
            ratio,
            start,
            end,
        } if (end - start).abs() >= std::f64::consts::TAU - 1e-9 => {
            d.add_sketch_ellipse(
                owner,
                xy(center),
                xy(center + major_axis),
                xy(center + normal.cross(major_axis) * ratio),
            )?;
        }
        CadKind::Polyline3d { points, closed } if points.len() > 1 => {
            let mut chain: Vec<_> = points.into_iter().map(xy).collect();
            if closed {
                chain.push(chain[0]);
            }
            d.add_sketch_lines(owner, &chain)?;
        }
        CadKind::LwPolyline {
            vertices,
            elevation,
            normal,
            closed,
        } if vertices.len() > 1 => {
            let point = |i: usize| {
                let v = vertices[i];
                Point3::new(v.x, v.y, elevation)
            };
            let project = |p| xy(from_ocs(p, normal));
            for i in 0..vertices.len() - usize::from(!closed) {
                let a = point(i);
                let b = point((i + 1) % vertices.len());
                let bulge = vertices[i].bulge;
                if a == b {
                    continue;
                }
                if bulge == 0. {
                    d.add_sketch_lines(owner, &[project(a), project(b)])?;
                } else {
                    let chord = b - a;
                    let mid = a + (chord + chord.cross(Vector3::Z) * bulge) * 0.5;
                    d.add_sketch_arc(owner, project(a), project(mid), project(b))?;
                }
            }
        }
        CadKind::Spline {
            degree,
            knots,
            control_points,
            weights,
            rational,
            periodic,
            knot_tolerance,
            fit,
            control_hull,
            ..
        } => {
            use cw_drawing::geometry2d::{PlaneFit, PlaneNurbs, SplineEntityData, SplineHeights};
            let along = |v: Vector3| cw_math::Vector2::new(v.x * scale, v.y * scale);
            // a spline off the sheet's plane keeps its heights, so that saving writes it back
            let heights = SplineHeights {
                control: control_points.iter().map(|q| q.z * scale).collect(),
                fit: fit
                    .as_ref()
                    .map(|f| f.points.iter().map(|q| q.z * scale).collect())
                    .unwrap_or_default(),
                tangents: fit.as_ref().map_or([0.0; 2], |f| {
                    [f.start_tangent.z * scale, f.end_tangent.z * scale]
                }),
            };
            let flat = heights.control.iter().all(|z| *z == 0.0)
                && heights.fit.iter().all(|z| *z == 0.0)
                && heights.tangents == [0.0; 2];
            let heights = (!flat).then_some(heights);
            let nurbs = PlaneNurbs {
                degree: degree as usize,
                knots,
                control_points: control_points.into_iter().map(xy).collect(),
                weights: if rational { weights } else { Vec::new() },
                periodic,
                // what the entity keeps besides its curve, so that saving writes it back
                entity: Some(Box::new(SplineEntityData {
                    fit: fit.map(|f| PlaneFit {
                        points: f.points.into_iter().map(xy).collect(),
                        start_tangent: along(f.start_tangent),
                        end_tangent: along(f.end_tangent),
                        tolerance: f.tolerance * scale,
                        parameterization: f.parameterization,
                    }),
                    control_hull,
                    knot_tolerance,
                    heights,
                })),
            };
            // a curve the drawing cannot evaluate is left out, as a zero-sweep arc is
            let drawable = cw_drawing::sketch::SketchEntity::Spline {
                nurbs: nurbs.clone(),
            }
            .geometry(1.0, Point2::ORIGIN)
            .is_some();
            if drawable {
                d.add_sketch_spline(owner, nurbs)?;
            }
        }
        _ => (),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A spline the drawing cannot draw is left out, as a zero-sweep arc is, rather than
    /// failing the whole drawing; one it can draw is kept.
    #[test]
    fn an_undrawable_spline_is_left_out() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let sheet = d.active_sheet();
        let name = d.add_sketch(sheet, "").unwrap();
        let owner = SketchOwner::Sketch(sheet, name);
        let spline = |x: f64| CadKind::Spline {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 1.0],
            control_points: vec![Point3::new(0.0, 0.0, 0.0), Point3::new(x, 1.0, 0.0)],
            weighted_points: Vec::new(),
            weights: Vec::new(),
            rational: false,
            knot_tolerance: 1e-9,
            closed: false,
            periodic: false,
            ends_match: false,
            fit: None,
            control_hull: false,
        };
        curve(&mut d, &owner, 1.0, spline(f64::INFINITY)).unwrap();
        assert!(d.sketches(sheet).unwrap()[0].entities().is_empty());
        curve(&mut d, &owner, 1.0, spline(1.0)).unwrap();
        assert_eq!(d.sketches(sheet).unwrap()[0].entities().len(), 1);
    }
}
