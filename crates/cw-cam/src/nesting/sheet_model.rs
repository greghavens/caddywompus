//! The manufacturing models of result sheets: a sheet as it is cut, for setups to machine.
//!
//! A sheet's model holds its placed parts, each lying on the plane z = 0 with its nesting face
//! up, and, when the study includes stock, a body as large and thick as the sheet with the
//! lines the unused rest of the sheet is cut off by. The parts follow the design: only their
//! places on the sheet are kept.
//!
//! [`NestingAsset::synchronize_models`] gives every sheet of a study that creates models its
//! model and drops the models of sheets that are gone. A model a setup machines is kept and
//! marked obsolete instead, and a model made by command is left as it is.

use super::authoring::NestComponentType;
use super::design_source::{
    authored_sketches, authoring, body_shape, descendants, effective_body, effective_face,
    effective_type, sketches, source_url,
};
use super::generate::pushed_to;
use super::model::{NestSegment, NestingAsset, PlacedItem, ResultSheet};
use super::nest_shape::ShapeFrame;
use cw_brep::{BRepBody, OrientedBoundingBox3D, TemporaryBRepManager};
use cw_design::geometry::{ProfileLoop, SketchCurve};
use cw_design::{ComponentKey, Design};
use cw_math::{Matrix4, Point3, Vector3};
use std::collections::{BTreeMap, BTreeSet};

/// Where each source's shape lies in its component, by source URL: the transforms (cm) that
/// take the component to the sheet's space for a part placed at the sheet's corner.
pub type PartFrames = BTreeMap<String, Matrix4>;

/// A part of a sheet's model.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ModelPart {
    /// The URL of the source it is an instance of.
    pub url: String,
    /// The transform from its component to the model (cm), by rows.
    pub transform: [[f64; 4]; 4],
}

/// The stock body of a sheet's model.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ModelStock {
    /// Name.
    pub name: String,
    /// Lower corner (mm).
    pub lower: (f64, f64, f64),
    /// Upper corner (mm).
    pub upper: (f64, f64, f64),
}

/// A sketch drawn in a sheet's model.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ModelSketch {
    /// Name.
    pub name: String,
    /// Height of its plane (mm).
    pub z: f64,
    /// Its curves (mm).
    pub segments: Vec<NestSegment>,
}

/// The manufacturing model of a result sheet.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SheetModel {
    /// Unique id, which the sheet's `working_model` names.
    pub id: String,
    /// Name: the labels of the sheet's study, its nest and the sheet.
    pub name: String,
    /// The sheet it was made for is gone.
    pub obsolete: bool,
    /// The placed parts.
    pub parts: Vec<ModelPart>,
    /// The stock body (`None`: the study does not include stock).
    pub stock: Option<ModelStock>,
    /// The remnant cuts and part outlines.
    pub sketches: Vec<ModelSketch>,
}

/// The evaluated geometry of a sheet's model (cm).
#[derive(Clone, Debug, Default)]
pub struct ModelGeometry {
    /// The bodies with their names.
    pub bodies: Vec<(String, BRepBody)>,
    /// The place of the stock among the bodies.
    pub stock: Option<usize>,
    /// The sketches with their names, each curve as a polyline.
    pub sketches: Vec<(String, Vec<Vec<Point3>>)>,
}

/// The body moved by a transform.
fn moved(body: &BRepBody, matrix: Matrix4) -> Option<BRepBody> {
    let mut body = cw_design::geometry::copy_body(body)?;
    TemporaryBRepManager::get()
        .transform(Some(&mut body), Some(matrix))
        .ok()?;
    Some(body)
}

/// The transform of a frame's space with the body's lowest point on z = 0.
fn standing(frame: &ShapeFrame, body: &BRepBody) -> Option<Matrix4> {
    let mut m = frame.matrix();
    let placed = moved(body, m)?;
    m.m[2][3] -= placed.exact_extent().min.z;
    Some(m)
}

/// The transform from a component to its nested shape's space (cm).
fn part_frame(design: &Design, component: ComponentKey, z_up: bool) -> Option<Matrix4> {
    if let Some((body, face)) = effective_face(design, component, z_up) {
        let mut frame = ShapeFrame::of_face(&body.brep, face)?;
        if effective_type(design, component) != NestComponentType::SheetMetal
            && authoring(design, component).is_flipped()
        {
            frame = frame.flipped();
        }
        return standing(&frame, &body.brep);
    }
    let sketch = super::design_source::effective_sketch(design, component)?;
    let plane = design.sketch_shapes(sketch).ok()?.plane;
    let v = |a: [f64; 3]| Vector3::new(a[0], a[1], a[2]);
    let [x, y, z] = plane.origin;
    let to_component = Matrix4::from_coordinate_system(
        Point3::new(x, y, z),
        v(plane.x_axis),
        v(plane.y_axis),
        v(plane.normal()),
    );
    let mut m = to_component.inverse();
    if authoring(design, component).is_flipped() {
        m.m[2][3] += super::design_source::effective_thickness(design, component, z_up) * 0.1;
    }
    Some(m)
}

/// The transforms of the design's nested shapes, by source URL, in a scene that is Z up or
/// not.
#[must_use]
pub fn part_frames(design: &Design, z_up: bool) -> PartFrames {
    components(design)
        .into_iter()
        .filter_map(|c| Some((source_url(design, c), part_frame(design, c, z_up)?)))
        .collect()
}

/// The root component and every component under it.
fn components(design: &Design) -> Vec<ComponentKey> {
    let root = design.root_component_key();
    let mut all = vec![root];
    all.extend(descendants(design, root));
    all
}

/// The transform of an item placed on a sheet (cm).
fn placement(item: &PlacedItem) -> Matrix4 {
    let (sin, cos) = item.angle.sin_cos();
    let side = if item.mirrored { -1.0 } else { 1.0 };
    let (x, y, z) = item.position;
    Matrix4::from_rows([
        [side * cos, -sin, 0.0, x * 0.1],
        [side * sin, cos, 0.0, y * 0.1],
        [0.0, 0.0, 1.0, z * 0.1],
        [0.0, 0.0, 0.0, 1.0],
    ])
}

/// A segment's points in order; an arc's are 5 degrees apart and include its extremes.
pub(super) fn polyline(segment: &NestSegment) -> Vec<(f64, f64)> {
    const STEP: f64 = std::f64::consts::PI / 36.0;
    match segment {
        NestSegment::Line { start, end, .. } => vec![*start, *end],
        NestSegment::Spline {
            start, end, points, ..
        } => std::iter::once(*start)
            .chain(points.iter().copied())
            .chain(std::iter::once(*end))
            .collect(),
        NestSegment::Arc {
            start,
            end,
            center,
            clockwise,
            ..
        } => {
            let angle = |p: &(f64, f64)| (p.1 - center.1).atan2(p.0 - center.0);
            let radius = (start.0 - center.0).hypot(start.1 - center.1);
            let (from, to) = if *clockwise {
                (end, start)
            } else {
                (start, end)
            };
            let a = angle(from);
            let mut b = angle(to);
            let whole = (start.0 - end.0).hypot(start.1 - end.1) < 1e-9;
            if whole || b <= a {
                b += std::f64::consts::TAU;
            }
            let mut points = vec![*from];
            let mut k = (a / STEP).floor() + 1.0;
            while k * STEP < b - 1e-9 {
                if k * STEP > a + 1e-9 {
                    let (sin, cos) = (k * STEP).sin_cos();
                    points.push((center.0 + radius * cos, center.1 + radius * sin));
                }
                k += 1.0;
            }
            points.push(*to);
            if *clockwise {
                points.reverse();
            }
            points
        }
    }
}

fn line(start: (f64, f64), end: (f64, f64)) -> NestSegment {
    NestSegment::Line {
        start,
        end,
        layer: 0,
        pen: 0,
    }
}

/// The lines the unused rest of a sheet is cut off by. `minimize` is the remnant optimization:
/// 1 cuts across the sheet's width, 2 along its length, 3 both ways round the parts. The parts,
/// inside `nested`, are pushed to the right or left and to the top or bottom of the sheet
/// (`lower` to `upper`); a cut closer than the frame to the sheet's far edge is not made, and
/// the other one then runs all the way.
fn remnant_cuts(
    minimize: i32,
    (to_right, to_top): (bool, bool),
    nested: [(f64, f64); 2],
    [lower, upper]: [(f64, f64); 2],
    frame: f64,
) -> Vec<NestSegment> {
    // the edges of the parts that face the rest of the sheet, and the sheet's edges there
    let (x, near_x, far_x) = if to_right {
        (nested[0].0, upper.0, lower.0)
    } else {
        (nested[1].0, lower.0, upper.0)
    };
    let (y, near_y, far_y) = if to_top {
        (nested[0].1, upper.1, lower.1)
    } else {
        (nested[1].1, lower.1, upper.1)
    };
    let room = |at: f64, far: f64, down: bool| {
        if down {
            far + frame <= at
        } else {
            at <= far - frame
        }
    };
    let across = matches!(minimize, 1 | 3) && room(x, far_x, to_right);
    let along = matches!(minimize, 2 | 3) && room(y, far_y, to_top);
    let mut cuts = Vec::new();
    if along {
        cuts.push(line((near_x, y), (if across { x } else { far_x }, y)));
    }
    if across {
        cuts.push(line((x, if along { y } else { far_y }), (x, near_y)));
    }
    cuts
}

/// The component name a source is shown by.
fn part_name(asset: &NestingAsset, url: &str) -> String {
    let source = asset.source(url);
    let path = source
        .and_then(|s| s.occurrence.as_deref())
        .unwrap_or_default();
    let last = path.rsplit('+').next().unwrap_or_default();
    match last.rsplit_once(':') {
        Some((name, _)) => name.to_owned(),
        None => last.to_owned(),
    }
}

impl SheetModel {
    /// Evaluates the model's geometry in the design as it is now. A part whose component is
    /// gone has none.
    ///
    /// Of a component nested by its body only that body is in the model; all bodies of a
    /// component nested by its authored sketches are.
    #[must_use]
    pub fn geometry(&self, design: &Design) -> ModelGeometry {
        let mut out = ModelGeometry::default();
        if let Some(stock) = &self.stock
            && let Some(body) = stock.body()
        {
            out.stock = Some(out.bodies.len());
            out.bodies.push((stock.name.clone(), body));
        }
        let by_url: BTreeMap<String, ComponentKey> = components(design)
            .into_iter()
            .map(|c| (source_url(design, c), c))
            .collect();
        let mut count = BTreeMap::<&str, usize>::new();
        for part in &self.parts {
            let Some(&component) = by_url.get(&part.url) else {
                continue;
            };
            let number = count.entry(&part.url).or_default();
            *number += 1;
            let name = format!(
                "{}:{number}",
                design.component_name(component).unwrap_or_default()
            );
            let matrix = Matrix4::from_rows(part.transform);
            for body in part_bodies(design, component) {
                if let Some(body) = moved(&body, matrix) {
                    out.bodies.push((name.clone(), body));
                }
            }
            for sketch in sketches(design, component) {
                let Ok(shapes) = design.sketch_shapes(sketch) else {
                    continue;
                };
                let curves = shapes
                    .curves
                    .iter()
                    .map(|curve| {
                        let points = match curve {
                            SketchCurve::Line { start, end } => vec![*start, *end],
                            SketchCurve::Polyline(points) => points.clone(),
                            SketchCurve::Circle { center, radius } => {
                                let mut ring = ProfileLoop::Circle {
                                    center: *center,
                                    radius: *radius,
                                }
                                .points();
                                ring.push(ring[0]);
                                ring
                            }
                        };
                        points
                            .into_iter()
                            .map(|p| matrix.transform_point(Point3::from(shapes.plane.to_world(p))))
                            .collect()
                    })
                    .collect();
                let label = design.entry_name(sketch).unwrap_or_default();
                out.sketches.push((format!("{name} {label}"), curves));
            }
        }
        for sketch in &self.sketches {
            let curves = sketch
                .segments
                .iter()
                .map(|s| {
                    polyline(s)
                        .into_iter()
                        .map(|(x, y)| Point3::new(x * 0.1, y * 0.1, sketch.z * 0.1))
                        .collect()
                })
                .collect();
            out.sketches.push((sketch.name.clone(), curves));
        }
        out
    }
}

/// The bodies of a component that its part shows.
fn part_bodies(design: &Design, component: ComponentKey) -> Vec<BRepBody> {
    let whole = effective_type(design, component) == NestComponentType::Sketch
        || (authoring(design, component).component_type() == NestComponentType::Body
            && !authored_sketches(design, component).is_empty());
    if whole {
        design
            .component_bodies(component)
            .unwrap_or_default()
            .into_iter()
            .filter_map(|b| body_shape(design, b))
            .collect()
    } else {
        effective_body(design, component)
            .map(|b| b.brep)
            .into_iter()
            .collect()
    }
}

impl ModelStock {
    /// The stock as a body (cm; `None` for a sheet without size).
    fn body(&self) -> Option<BRepBody> {
        let (l, u) = (self.lower, self.upper);
        let mid = |a: f64, b: f64| (a + b) * 0.05;
        let size = |a: f64, b: f64| (b - a) * 0.1;
        let boxed = OrientedBoundingBox3D::create(
            Point3::new(mid(l.0, u.0), mid(l.1, u.1), mid(l.2, u.2)),
            Vector3::X,
            Vector3::Y,
            size(l.0, u.0),
            size(l.1, u.1),
            size(l.2, u.2),
        )
        .ok()?;
        TemporaryBRepManager::get().create_box(&boxed).ok()
    }
}

impl NestingAsset {
    /// The manufacturing model with an id.
    #[must_use]
    pub fn sheet_model(&self, id: &str) -> Option<&SheetModel> {
        self.sheet_models.iter().find(|m| m.id == id)
    }

    /// Builds the model of a sheet from where its parts are placed.
    fn build_model(
        &self,
        study: usize,
        nest: usize,
        sheet: &ResultSheet,
        frames: &PartFrames,
    ) -> SheetModel {
        let record = &self.studies[study];
        let owner = &record.nests[nest];
        let flag = |name: &str| record.props.get(name).is_some_and(|v| *v == 1.0);
        let parts: Vec<ModelPart> = sheet
            .items
            .iter()
            .filter_map(|item| {
                let mut m = *frames.get(&item.url)?;
                m.transform_by(&placement(item));
                Some(ModelPart {
                    url: item.url.clone(),
                    transform: m.m,
                })
            })
            .collect();
        let shapes: Vec<Vec<NestSegment>> =
            serde_json::from_str(&sheet.result_file).unwrap_or_default();
        let mut sketches = Vec::new();
        if flag("isShowPartOutline") {
            for (item, shape) in sheet.items.iter().zip(&shapes) {
                sketches.push(ModelSketch {
                    name: part_name(self, &item.url),
                    z: 0.0,
                    segments: shape.clone(),
                });
            }
        }
        let mut stock = None;
        if flag("isIncludeStock") {
            let material = self.material(&owner.material_id);
            stock = Some(ModelStock {
                name: format!(
                    "Stock {}",
                    material.map_or("", |m| m.material_type.as_str())
                ),
                lower: sheet.lower,
                upper: sheet.upper,
            });
            let points: Vec<_> = shapes.iter().flatten().flat_map(polyline).collect();
            if let Some(&first) = points.first() {
                let (mut lo, mut hi) = (first, first);
                for &(x, y) in &points {
                    lo = (lo.0.min(x), lo.1.min(y));
                    hi = (hi.0.max(x), hi.1.max(y));
                }
                let (lower, upper) = (sheet.lower, sheet.upper);
                // as the sheet was nested, whatever the study and the material say now
                let pushed = sheet.pushed_to.unwrap_or_else(|| {
                    pushed_to(self.nest_property(study, nest, "cornerPosition") as i32)
                });
                let frame = sheet
                    .frame
                    .unwrap_or_else(|| self.nest_property(study, nest, "frameWidth"));
                let segments = remnant_cuts(
                    self.nest_property(study, nest, "requestedMinimization") as i32,
                    pushed,
                    [lo, hi],
                    [(lower.0, lower.1), (upper.0, upper.1)],
                    frame,
                );
                if !segments.is_empty() {
                    sketches.push(ModelSketch {
                        name: "Remnant cut".into(),
                        z: sheet.thickness,
                        segments,
                    });
                }
            }
        }
        SheetModel {
            id: uuid::Uuid::new_v4().to_string(),
            name: format!("{}-{}-{}", record.label, owner.label, sheet.label),
            obsolete: false,
            parts,
            stock,
            sketches,
        }
    }

    /// Creates the manufacturing model of a sheet by command, and returns its id with a note
    /// when not every part could be placed. A sheet that has a model keeps it.
    ///
    /// # Errors
    /// The sheet is missing.
    pub fn create_sheet_model(
        &mut self,
        (study, nest, sheet): (usize, usize, usize),
        frames: &PartFrames,
    ) -> Result<(String, Option<String>), String> {
        let record = self
            .studies
            .get(study)
            .and_then(|s| s.nests.get(nest)?.sheets.get(sheet))
            .ok_or("the nest sheet is no longer valid")?;
        if let Some(id) = &record.working_model
            && self.sheet_model(id).is_some()
        {
            return Ok((id.clone(), None));
        }
        let wanted = record.items.len();
        let model = self.build_model(study, nest, record, frames);
        let placed = model.parts.len();
        let id = model.id.clone();
        self.transact("Create Manufacturing Model", |asset| {
            let s = &mut asset.studies[study].nests[nest].sheets[sheet];
            s.working_model = Some(id.clone());
            s.model_by_command = true;
            asset.sheet_models.push(model);
            Some(())
        });
        let note = (placed != wanted).then(|| {
            format!(
                "the manufacturing model was created, but only {placed} of {wanted} parts \
                 could be placed"
            )
        });
        Ok((id, note))
    }

    /// Brings the manufacturing models in line with the result sheets; returns whether
    /// anything changed. `in_use` holds the ids of the models that setups machine.
    pub fn synchronize_models(&mut self, frames: &PartFrames, in_use: &BTreeSet<String>) -> bool {
        let mut models = self.sheet_models.clone();
        let mut kept = BTreeSet::new();
        for s in &self.studies {
            let auto = s.props.get("isAutoCreateModel").is_some_and(|v| *v == 1.0);
            for sheet in s.nests.iter().flat_map(|n| &n.sheets) {
                if auto || sheet.model_by_command {
                    kept.extend(sheet.working_model.clone());
                }
            }
        }
        models.retain_mut(|m| {
            if kept.contains(&m.id) {
                return true;
            }
            m.obsolete = true;
            in_use.contains(&m.id)
        });
        let live: BTreeSet<String> = models
            .iter()
            .filter(|m| !m.obsolete)
            .map(|m| m.id.clone())
            .collect();
        let mut studies = self.studies.clone();
        for (i, s) in studies.iter_mut().enumerate() {
            let auto = s.props.get("isAutoCreateModel").is_some_and(|v| *v == 1.0);
            for (j, n) in s.nests.iter_mut().enumerate() {
                for sheet in &mut n.sheets {
                    if sheet
                        .working_model
                        .as_ref()
                        .is_some_and(|id| !live.contains(id))
                    {
                        sheet.working_model = None;
                    }
                    if auto && sheet.working_model.is_none() && !sheet.model_by_command {
                        let model = self.build_model(i, j, sheet, frames);
                        sheet.working_model = Some(model.id.clone());
                        models.push(model);
                    }
                }
            }
        }
        if models == self.sheet_models && studies == self.studies {
            return false;
        }
        self.transact("SyncWorkingModels", |asset| {
            asset.studies = studies;
            asset.sheet_models = models;
            Some(())
        });
        true
    }
}

#[cfg(test)]
#[path = "sheet_model_tests.rs"]
mod tests;
