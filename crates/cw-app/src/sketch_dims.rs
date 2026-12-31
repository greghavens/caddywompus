//! The dimensions and constraints of the open sketch in the canvas: each dimension's value
//! at its text position with the lines that show what it measures, and Edit Dimension, a
//! double-click on the value that types a new expression for the dimension's parameter; a
//! symbol for each constraint beside the geometry it holds. A click selects a dimension or
//! a constraint, and Delete removes it.

use std::collections::BTreeMap;

use cw_design::geometry::SketchCurve;
use cw_design::sketch_geometry::{DimensionKind, DimensionOrientations, GeometricConstraint};
use cw_design::{Design, EntryKey, ParamKey};
use eframe::egui;

use crate::camera::Camera;
use crate::shell::Shell;
use crate::viewport::ViewRect;

type P = [f64; 2];

/// A dimension as the canvas draws it, in sketch space.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Drawn {
    /// The parameter that drives it.
    pub(crate) parameter: ParamKey,
    /// Its value as shown.
    pub(crate) text: String,
    /// Where the value stands.
    pub(crate) at: P,
    /// The dimension and extension lines.
    pub(crate) lines: Vec<[P; 2]>,
}

fn add(a: P, b: P, k: f64) -> P {
    [a[0] + b[0] * k, a[1] + b[1] * k]
}
fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn unit(a: P) -> Option<P> {
    let l = a[0].hypot(a[1]);
    (l > 1e-12).then(|| [a[0] / l, a[1] / l])
}

/// Makes or changes a dimension, and takes that back when the sketch cannot have its value.
pub(crate) fn taken(
    design: &mut Design,
    change: impl FnOnce(&mut Design) -> Result<ParamKey, cw_design::DesignError>,
) -> Result<(), String> {
    let message = |e: cw_design::DesignError| e.message().to_owned();
    design.begin_transaction("dimension");
    let done = change(design).map_err(message).and_then(|p| {
        if design.sketch_dimension_is_met(p).map_err(message)? {
            Ok(())
        } else {
            Err("the sketch cannot take this value".to_owned())
        }
    });
    if done.is_ok() {
        design.commit_transaction();
    } else {
        design.abort_transaction().map_err(message)?;
    }
    done
}

/// The arc of an angle at `v` between the lines along `one` and `two`, at the distance of
/// `text`, with a line out to the arc from an end of a line that stops short of it. The
/// angle is the one between the rays to the two points, or the one beside it; of the two
/// sectors that have it the arc takes the one nearer the text.
fn angle_lines(v: P, one: P, two: P, beside: bool, text: P) -> Option<Vec<[P; 2]>> {
    let (u, w) = (unit(sub(one, v))?, unit(sub(two, v))?);
    let out = sub(text, v);
    let radius = out[0].hypot(out[1]);
    if (u[0] * w[1] - u[1] * w[0]).abs() < 1e-9 || radius < 1e-9 {
        return None;
    }
    let back = |d: P| [-d[0], -d[1]];
    let w = if beside { back(w) } else { w };
    let (u, w) = if dot(out, add(u, w, 1.0)) < 0.0 {
        (back(u), back(w))
    } else {
        (u, w)
    };
    let start = u[1].atan2(u[0]);
    let sweep = (u[0] * w[1] - u[1] * w[0]).atan2(dot(u, w));
    let steps = (sweep.abs().to_degrees() / 5.0).ceil().max(1.0);
    let at = |k: f64| {
        let (sin, cos) = (start + sweep * k / steps).sin_cos();
        [v[0] + radius * cos, v[1] + radius * sin]
    };
    let mut lines = Vec::new();
    let mut k = 0.0;
    while k < steps {
        lines.push([at(k), at(k + 1.0)]);
        k += 1.0;
    }
    for (end, dir) in [(one, u), (two, w)] {
        let reach = dot(sub(end, v), dir);
        if reach < radius {
            lines.push([add(v, dir, reach.max(0.0)), add(v, dir, radius)]);
        }
    }
    Some(lines)
}

/// The lines of a distance from `p` to `q` along `dir`, the dimension line through `text`.
fn distance_lines(p: P, q: P, dir: P, text: P) -> Vec<[P; 2]> {
    let across = [-dir[1], dir[0]];
    let out = |from: P| add(from, across, dot(sub(text, from), across));
    let (a, b) = (out(p), out(q));
    // The line reaches a value that stands beyond an end.
    let along = dot(sub(text, a), dir);
    let span = dot(sub(b, a), dir);
    let mut lines = vec![[p, a], [q, b], [a, b]];
    if along < span.min(0.0) || along > span.max(0.0) {
        lines.push([a, text]);
    }
    lines
}

/// The dimensions of a sketch as the canvas draws them; lengths in `unit`.
pub(crate) fn drawn(
    design: &Design,
    sketch: EntryKey,
    length: cw_units::ComplexUnit,
) -> Vec<Drawn> {
    let (Ok(dimensions), Ok(shapes)) = (
        design.sketch_dimensions(sketch),
        design.sketch_shapes(sketch),
    ) else {
        return Vec::new();
    };
    let slots: BTreeMap<usize, usize> = design
        .sketch_curves(sketch)
        .unwrap_or_default()
        .into_iter()
        .map(|(id, i, _, _)| (id, i))
        .collect();
    let curve = |id: usize| shapes.curves.get(*slots.get(&id)?);
    let point = |id: usize| {
        let p = design.sketch_point(sketch, id).ok()?.geometry();
        Some([p.x, p.y])
    };
    let line = |id: usize| match curve(id)? {
        SketchCurve::Line { start, end } => Some((*start, *end)),
        _ => None,
    };
    let number = |v: f64| crate::modeling::short(v);
    dimensions
        .into_iter()
        .map(|(parameter, d)| {
            let text = d.text_position();
            let at = [text.x, text.y];
            let value = d.value();
            let shown = number(length.from_internal(value));
            let (text, lines) = match d.kind() {
                DimensionKind::Linear {
                    entity_one,
                    entity_two,
                    orientation,
                } => {
                    let lines = point(*entity_one)
                        .zip(point(*entity_two))
                        .and_then(|(p, q)| {
                            let dir = match orientation {
                                DimensionOrientations::Aligned => unit(sub(q, p))?,
                                DimensionOrientations::Horizontal => [1.0, 0.0],
                                DimensionOrientations::Vertical => [0.0, 1.0],
                            };
                            Some(distance_lines(p, q, dir, at))
                        });
                    (shown, lines)
                }
                DimensionKind::Offset {
                    line: base,
                    entity_two,
                }
                | DimensionKind::LinearDiameter {
                    line: base,
                    entity_two,
                } => {
                    let other = point(*entity_two).or_else(|| {
                        line(*entity_two).map(|(s, e)| [(s[0] + e[0]) / 2.0, (s[1] + e[1]) / 2.0])
                    });
                    let lines = line(*base).zip(other).and_then(|((s, e), q)| {
                        let along = unit(sub(e, s))?;
                        let foot = add(s, along, dot(sub(q, s), along));
                        Some(distance_lines(foot, q, unit(sub(q, foot))?, at))
                    });
                    let mark = if matches!(d.kind(), DimensionKind::LinearDiameter { .. }) {
                        "Ø"
                    } else {
                        ""
                    };
                    (format!("{mark}{shown}"), lines)
                }
                DimensionKind::Angular {
                    line_one, line_two, ..
                } => {
                    // From the middle of each line to the value.
                    let middle = |id: usize| {
                        line(id).map(|(s, e)| [(s[0] + e[0]) / 2.0, (s[1] + e[1]) / 2.0])
                    };
                    let lines = middle(*line_one)
                        .zip(middle(*line_two))
                        .map(|(p, q)| vec![[p, at], [q, at]]);
                    (format!("{}°", number(value.to_degrees())), lines)
                }
                DimensionKind::AngularPoints {
                    vertex,
                    first,
                    second,
                    supplementary,
                } => {
                    let lines = point(*vertex)
                        .zip(point(*first).zip(point(*second)))
                        .and_then(|(v, (p, q))| angle_lines(v, p, q, *supplementary, at));
                    (format!("{}°", number(value.to_degrees())), lines)
                }
                DimensionKind::ConcentricCircle { circle_one, .. } => {
                    let lines = curve(*circle_one).and_then(|c| match c {
                        SketchCurve::Circle { center, radius } => {
                            let out = unit(sub(at, *center))?;
                            Some(vec![[add(*center, out, *radius), at]])
                        }
                        _ => None,
                    });
                    (shown, lines)
                }
                kind => {
                    let (mark, entity) = match kind {
                        DimensionKind::Diameter { entity } => ("Ø", Some(*entity)),
                        DimensionKind::Radial { entity } => ("R", Some(*entity)),
                        DimensionKind::EllipseMajorRadius { ellipse }
                        | DimensionKind::EllipseMinorRadius { ellipse } => ("R", Some(*ellipse)),
                        _ => ("", None),
                    };
                    let lines = entity.and_then(curve).and_then(|c| match c {
                        SketchCurve::Circle { center, .. } => Some(vec![[*center, at]]),
                        SketchCurve::Polyline(p) => Some(vec![[*p.get(p.len() / 2)?, at]]),
                        SketchCurve::Line { .. } => None,
                    });
                    (format!("{mark}{shown}"), lines)
                }
            };
            Drawn {
                parameter,
                text,
                at,
                lines: lines.unwrap_or_default(),
            }
        })
        .collect()
}

/// A line in a symbol's unit square, Y down.
type Stroke = [[f32; 2]; 2];
/// A circle in a symbol's unit square: centre and radius.
type Ring = ([f32; 2], f32);

/// The strokes and circles of a constraint's symbol.
fn strokes(command: &str) -> (Vec<Stroke>, Vec<Ring>) {
    match command {
        "ConstraintHorizontal" => (vec![[[0.1, 0.5], [0.9, 0.5]]], vec![]),
        "ConstraintVertical" => (vec![[[0.5, 0.1], [0.5, 0.9]]], vec![]),
        "ConstraintParallel" => (
            vec![[[0.2, 0.9], [0.5, 0.1]], [[0.5, 0.9], [0.8, 0.1]]],
            vec![],
        ),
        "ConstraintPerpendicular" => (
            vec![[[0.1, 0.85], [0.9, 0.85]], [[0.5, 0.85], [0.5, 0.1]]],
            vec![],
        ),
        "ConstraintCollinear" => (
            vec![[[0.05, 0.5], [0.4, 0.5]], [[0.6, 0.5], [0.95, 0.5]]],
            vec![],
        ),
        "ConstraintEqual" => (
            vec![[[0.15, 0.35], [0.85, 0.35]], [[0.15, 0.65], [0.85, 0.65]]],
            vec![],
        ),
        "ConstraintTangent" => (vec![[[0.05, 0.9], [0.95, 0.9]]], vec![([0.5, 0.55], 0.35)]),
        "ConstraintConcentric" => (vec![], vec![([0.5, 0.5], 0.42), ([0.5, 0.5], 0.18)]),
        "ConstraintMidPoint" => (
            vec![
                [[0.1, 0.85], [0.9, 0.85]],
                [[0.9, 0.85], [0.5, 0.15]],
                [[0.5, 0.15], [0.1, 0.85]],
            ],
            vec![],
        ),
        "ConstraintSymmetry" => (
            vec![
                [[0.5, 0.05], [0.5, 0.95]],
                [[0.3, 0.2], [0.1, 0.5]],
                [[0.1, 0.5], [0.3, 0.8]],
                [[0.7, 0.2], [0.9, 0.5]],
                [[0.9, 0.5], [0.7, 0.8]],
            ],
            vec![],
        ),
        "ConstraintSmooth" => (
            vec![
                [[0.05, 0.8], [0.3, 0.7]],
                [[0.3, 0.7], [0.5, 0.5]],
                [[0.5, 0.5], [0.7, 0.3]],
                [[0.7, 0.3], [0.95, 0.2]],
            ],
            vec![],
        ),
        // Coincident, and a polygon: a point on lines.
        _ => (
            vec![[[0.1, 0.9], [0.5, 0.5]], [[0.5, 0.5], [0.9, 0.9]]],
            vec![([0.5, 0.5], 0.16)],
        ),
    }
}

/// A constraint's symbol: the command that makes it, and where it stands.
pub(crate) fn symbols(design: &Design, sketch: EntryKey) -> Vec<(&'static str, P)> {
    use GeometricConstraint as C;
    let (Ok(constraints), Ok(shapes)) = (
        design.sketch_constraints(sketch),
        design.sketch_shapes(sketch),
    ) else {
        return Vec::new();
    };
    let slots: BTreeMap<usize, usize> = design
        .sketch_curves(sketch)
        .unwrap_or_default()
        .into_iter()
        .map(|(id, i, _, _)| (id, i))
        .collect();
    // On a curve, or at a point.
    let place = |id: usize| -> Option<P> {
        if let Some(i) = slots.get(&id) {
            return match shapes.curves.get(*i)? {
                SketchCurve::Line { start, end } => {
                    Some([(start[0] + end[0]) / 2.0, (start[1] + end[1]) / 2.0])
                }
                SketchCurve::Circle { center, radius } => Some([center[0], center[1] + radius]),
                SketchCurve::Polyline(p) => p.get(p.len() / 2).copied(),
            };
        }
        let p = design.sketch_point(sketch, id).ok()?.geometry();
        Some([p.x, p.y])
    };
    constraints
        .iter()
        .map(|c| {
            let command = match c {
                C::Coincident { .. } | C::CoincidentToSurface { .. } => "ConstraintCoincident",
                C::Concentric { .. } => "ConstraintConcentric",
                C::Collinear { .. } => "ConstraintCollinear",
                C::Tangent { .. } => "ConstraintTangent",
                C::Smooth { .. } => "ConstraintSmooth",
                C::Parallel { .. } => "ConstraintParallel",
                C::Perpendicular { .. } => "ConstraintPerpendicular",
                C::Equal { .. } => "ConstraintEqual",
                C::Symmetry { .. } => "ConstraintSymmetry",
                C::MidPoint { .. } => "ConstraintMidPoint",
                C::Polygon { .. } => "ShapePolygonInscribed",
                C::Horizontal { .. } | C::HorizontalPoints { .. } => "ConstraintHorizontal",
                C::Vertical { .. } | C::VerticalPoints { .. } => "ConstraintVertical",
            };
            let entities = c.entities();
            // Beside the entity that gave way: the second one.
            let at = entities
                .get(1)
                .or_else(|| entities.first())
                .and_then(|id| place(*id))
                .unwrap_or([f64::NAN; 2]);
            (command, at)
        })
        .collect()
}

/// The selection id of a constraint or dimension of a sketch.
fn mark_id(kind: &str, sketch: EntryKey, which: &str) -> String {
    format!("{kind}:{sketch:?}:{which}")
}

impl Shell {
    /// Deletes the selected constraints and dimensions of the open sketch as one undo step;
    /// whether any was selected.
    pub(crate) fn delete_selected_marks(&mut self) -> bool {
        let Some(sketch) = self.sketch.as_ref().map(|s| s.sketch) else {
            return false;
        };
        let Some(doc) = self.app.documents.active_mut() else {
            return false;
        };
        let picked: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let design = doc.design();
        let constraints: Vec<usize> = (0..design
            .sketch_constraints(sketch)
            .map_or(0, <[GeometricConstraint]>::len))
            .filter(|i| picked.contains(&mark_id("constraint", sketch, &i.to_string())))
            .collect();
        let dimensions: Vec<ParamKey> = design
            .sketch_dimensions(sketch)
            .unwrap_or_default()
            .into_iter()
            .map(|(p, _)| p)
            .filter(|p| picked.contains(&mark_id("dimension", sketch, &format!("{p:?}"))))
            .collect();
        if constraints.is_empty() && dimensions.is_empty() {
            return false;
        }
        let design = doc.design_mut();
        design.begin_transaction("delete constraints");
        // From the last one, so the places of the others stay.
        let result = constraints
            .iter()
            .rev()
            .try_for_each(|i| design.delete_sketch_constraint(sketch, *i))
            .and_then(|()| {
                dimensions
                    .iter()
                    .try_for_each(|p| design.delete_sketch_dimension(sketch, *p))
            });
        match result {
            Ok(()) => {
                design.commit_transaction();
                doc.selection.clear();
            }
            Err(e) => {
                let _ = design.abort_transaction();
                self.status = format!("Delete: {}", e.message());
            }
        }
        true
    }

    /// Selects a constraint or dimension clicked in the canvas.
    fn pick_mark(&mut self, ui: &egui::Ui, category: &str, id: String) {
        let m = ui.input(|i| i.modifiers);
        if let Some(doc) = self.app.documents.active_mut() {
            crate::viewport::click(
                &mut doc.selection,
                Some(crate::selection::Selection::new(
                    crate::selection::EntityRef::new(category, id),
                    None,
                )),
                crate::viewport::Modifiers {
                    shift: m.shift,
                    ctrl: m.ctrl || m.command,
                },
            );
        }
    }

    /// Draws the open sketch's constraint symbols, those at one place side by side.
    fn constraint_symbols(
        &mut self,
        ui: &egui::Ui,
        painter: &egui::Painter,
        screen: &dyn Fn(P) -> Option<egui::Pos2>,
        sketch: EntryKey,
        color: egui::Color32,
    ) {
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let marks = symbols(doc.design(), sketch);
        let selected: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let mut taken: Vec<(egui::Pos2, f32)> = Vec::new();
        let mut picked = None;
        for (i, (command, at)) in marks.into_iter().enumerate() {
            let Some(at) = screen(at).filter(|p| p.x.is_finite() && p.y.is_finite()) else {
                continue;
            };
            let step = match taken.iter_mut().find(|(p, _)| p.distance(at) < 4.0) {
                Some((_, n)) => {
                    *n += 1.0;
                    *n
                }
                None => {
                    taken.push((at, 0.0));
                    0.0
                }
            };
            let area = egui::Rect::from_min_size(
                at + egui::vec2(6.0 + 16.0 * step, 6.0),
                egui::vec2(14.0, 14.0),
            );
            let id = mark_id("constraint", sketch, &i.to_string());
            let response = ui.interact(area, ui.scope_id().with(&id), egui::Sense::click());
            let color = if selected.contains(&id) {
                crate::theme::highlight::SELECTED_EDGE
            } else if response.hovered() {
                crate::theme::highlight::HOVER_EDGE
            } else {
                color
            };
            let at = |p: [f32; 2]| area.min + area.size() * egui::vec2(p[0], p[1]);
            let stroke = egui::Stroke::new(1.2, color);
            let (lines, circles) = strokes(command);
            for [a, b] in lines {
                painter.line_segment([at(a), at(b)], stroke);
            }
            for (centre, r) in circles {
                painter.circle_stroke(at(centre), r * area.width(), stroke);
            }
            if response.clicked() {
                picked = Some(id);
            }
        }
        if let Some(id) = picked {
            self.pick_mark(ui, "SketchConstraints", id);
        }
    }

    /// Draws the open sketch's dimensions; a double-click on one opens Edit Dimension.
    pub(crate) fn sketch_dimensions(
        &mut self,
        ui: &egui::Ui,
        painter: &egui::Painter,
        camera: &Camera,
        rect: ViewRect,
        origin: egui::Pos2,
        color: egui::Color32,
    ) {
        let Some((sketch, plane)) = self.sketch.as_ref().map(|s| (s.sketch, s.plane)) else {
            return;
        };
        let length = crate::grid_dialogs::active_unit(self).unit();
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        #[allow(clippy::cast_possible_truncation)]
        let screen = |p: P| {
            let w = plane.to_world(p);
            crate::viewport::project(camera, rect, cw_math::Point3::new(w[0], w[1], w[2]))
                .map(|q| egui::pos2(origin.x + q[0] as f32, origin.y + q[1] as f32))
        };
        let selected: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let mut open = None;
        let mut picked = None;
        for d in drawn(doc.design(), sketch, length) {
            let id = mark_id("dimension", sketch, &format!("{:?}", d.parameter));
            let color = if selected.contains(&id) {
                crate::theme::highlight::SELECTED_EDGE
            } else {
                color
            };
            for [a, b] in &d.lines {
                if let (Some(a), Some(b)) = (screen(*a), screen(*b)) {
                    painter.line_segment([a, b], egui::Stroke::new(1.0, color.gamma_multiply(0.6)));
                }
            }
            let Some(at) = screen(d.at) else {
                continue;
            };
            let galley =
                painter.layout_no_wrap(d.text.clone(), egui::FontId::proportional(12.0), color);
            let area = egui::Rect::from_center_size(at, galley.size()).expand(3.0);
            let response = ui.interact(
                area,
                ui.scope_id()
                    .with(("dimension", format!("{:?}", d.parameter))),
                egui::Sense::click(),
            );
            if response.hovered() {
                painter.rect_filled(area, 2.0, color.gamma_multiply(0.2));
            }
            painter.galley(area.min + egui::vec2(3.0, 3.0), galley, color);
            if response.double_clicked() {
                open = Some(d.parameter);
            } else if response.clicked() {
                picked = Some(id);
            }
        }
        self.constraint_symbols(ui, painter, &screen, sketch, color);
        if let Some(id) = picked {
            self.pick_mark(ui, "SketchDimensions", id);
        }
        if let Some(parameter) = open {
            self.edit_dimension(parameter);
        }
    }

    /// Opens Edit Dimension with the parameter's expression as typed.
    pub(crate) fn edit_dimension(&mut self, parameter: ParamKey) {
        let text = self
            .app
            .documents
            .active()
            .and_then(|d| d.design().parameter_expression(parameter).ok())
            .unwrap_or_default();
        if let Some(session) = self.sketch.as_mut() {
            session.dimension = Some((parameter, text));
        }
    }

    /// Gives the edited dimension's parameter a new expression.
    pub(crate) fn apply_dimension(
        &mut self,
        parameter: ParamKey,
        text: &str,
    ) -> Result<(), String> {
        let length = crate::grid_dialogs::active_unit(self).unit().to_string();
        let doc = self
            .app
            .documents
            .active_mut()
            .ok_or_else(|| "no design is open".to_owned())?;
        let design = doc.design_mut();
        let message = |e: cw_design::DesignError| e.message().to_owned();
        let angle = design
            .parameter_role(parameter)
            .map_err(message)?
            .is_some_and(|r| r.starts_with("Angular"));
        let text = text.trim();
        let text = if text.parse::<f64>().is_ok() {
            format!("{text} {}", if angle { "deg" } else { length.as_str() })
        } else {
            text.to_owned()
        };
        taken(design, |design| {
            design.set_parameter_expression(parameter, &text)?;
            Ok(parameter)
        })
    }

    /// Draws the Edit Dimension field: Enter or OK takes the value, Escape leaves it.
    pub(crate) fn dimension_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some((parameter, mut text)) = self.sketch.as_mut().and_then(|s| s.dimension.take())
        else {
            return;
        };
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(egui::RichText::new("EDIT DIMENSION").size(11.0))
            .id(egui::Id::unique("edit-dimension"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Value");
                    ui.text_edit_singleline(&mut text);
                });
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel |= ui.button("Cancel").clicked();
                    ok |= ui.button("OK").clicked();
                });
            });
        ctx.input(|i| {
            ok |= i.key_pressed(egui::Key::Enter);
            cancel |= i.key_pressed(egui::Key::Escape);
        });
        if cancel {
            return;
        }
        if ok {
            match self.apply_dimension(parameter, &text) {
                Ok(()) => return,
                Err(message) => self.status = format!("Edit Dimension: {message}"),
            }
        }
        if let Some(session) = self.sketch.as_mut() {
            session.dimension = Some((parameter, text));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;
    use cw_design::geometry::SketchPlane;
    use cw_design::sketch_geometry::{SketchDimensionInput, SketchDistanceAxis, SketchPointRef};

    #[test]
    fn dimensions_show_their_values_and_take_new_ones() {
        let mut ui = Shell::new(Application::start(None));
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.edit_sketch_entry(k).unwrap();
        let a = d.add_sketch_line(k, [0.; 3], [4., 0., 0.]).unwrap();
        let b = d.add_sketch_line(k, [0., 1., 0.], [3., 4., 0.]).unwrap();
        let c = d.add_sketch_circle(k, [9., 9., 0.], 1.5).unwrap();
        let width = d
            .add_sketch_dimension_between(
                k,
                SketchDimensionInput::Distance {
                    points: [SketchPointRef::Start(a), SketchPointRef::End(a)],
                    axis: SketchDistanceAxis::Aligned,
                    text: [2., -1., 0.],
                },
                "",
            )
            .unwrap();
        let angle = d
            .add_sketch_dimension_between(
                k,
                SketchDimensionInput::Angular {
                    lines: [a, b],
                    text: [3., 1., 0.],
                },
                "",
            )
            .unwrap();
        d.add_sketch_dimension_between(
            k,
            SketchDimensionInput::Diameter {
                curve: c,
                text: [11., 11., 0.],
            },
            "",
        )
        .unwrap();
        ui.sync_sketch();
        let shown = |ui: &Shell| {
            let length = crate::grid_dialogs::active_unit(ui).unit();
            drawn(ui.app.documents.active().unwrap().design(), k, length)
        };
        let all = shown(&ui);
        let texts: Vec<&str> = all.iter().map(|d| d.text.as_str()).collect();
        assert_eq!(texts, ["40", "45°", "Ø30"]);
        assert_eq!(
            all[0].lines,
            [
                [[0., 0.], [0., -1.]],
                [[4., 0.], [4., -1.]],
                [[0., -1.], [4., -1.]]
            ]
        );
        ui.edit_dimension(width);
        let session = ui.sketch.as_ref().unwrap();
        assert_eq!(session.dimension.as_ref().unwrap().0, width);
        ui.apply_dimension(width, "55").unwrap();
        ui.apply_dimension(angle, "30").unwrap();
        assert!(ui.apply_dimension(width, "no such name").is_err());
        let texts: Vec<String> = shown(&ui).into_iter().map(|d| d.text).collect();
        assert_eq!(texts, ["55", "30°", "Ø30"]);
    }

    #[test]
    fn a_three_point_angle_draws_the_sector_it_measures() {
        let mut ui = Shell::new(Application::start(None));
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let (sin, cos) = 60_f64.to_radians().sin_cos();
        let points = [[4., 0.], [0., 0.], [4. * cos, 4. * sin]]
            .map(|p| SketchPointRef::Entity(d.add_sketch_point(k, [p[0], p[1], 0.]).unwrap()));
        // Inside the angle, and in the sector beside it.
        for (text, wanted, from) in [([2., 1.], 60., 0.), ([-1., 1.], 120., 60.)] {
            d.add_sketch_dimension_between(
                k,
                SketchDimensionInput::AngularPoints {
                    points,
                    text: [text[0], text[1], 0.],
                },
                "",
            )
            .unwrap();
            let length = crate::grid_dialogs::active_unit(&Shell::new(Application::start(None)));
            let all = drawn(d, k, length.unit());
            assert_eq!(all[0].text, format!("{wanted}°"));
            let radius = text[0].hypot(text[1]);
            let arc: Vec<P> = all[0]
                .lines
                .iter()
                .filter(|l| l.iter().all(|p| (p[0].hypot(p[1]) - radius).abs() < 1e-9))
                .flatten()
                .copied()
                .collect();
            let turns = arc
                .iter()
                .map(|p| (p[1].atan2(p[0]).to_degrees() + 90.).rem_euclid(360.) - 90.);
            let low = turns.clone().fold(f64::MAX, f64::min);
            let high = turns.fold(f64::MIN, f64::max);
            assert!((low - from).abs() < 1e-6 && (high - from - wanted).abs() < 1e-6);
            d.undo().unwrap();
        }
    }

    #[test]
    fn a_changed_angle_draws_the_sector_it_measures_not_the_one_of_its_text() {
        use cw_design::sketch_geometry::SketchItem;
        let mut ui = Shell::new(Application::start(None));
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.edit_sketch_entry(k).unwrap();
        let (sin, cos) = 60_f64.to_radians().sin_cos();
        let points = [[4., 0.], [0., 0.], [4. * cos, 4. * sin]]
            .map(|p| SketchPointRef::Entity(d.add_sketch_point(k, [p[0], p[1], 0.]).unwrap()));
        for held in &points[..2] {
            d.set_sketch_item_fixed(k, SketchItem::Point(*held), true)
                .unwrap();
        }
        let (sin, cos) = 30_f64.to_radians().sin_cos();
        let angle = d
            .add_sketch_dimension_between(
                k,
                SketchDimensionInput::AngularPoints {
                    points,
                    text: [2. * cos, 2. * sin, 0.],
                },
                "",
            )
            .unwrap();
        ui.sync_sketch();
        ui.apply_dimension(angle, "20").unwrap();
        let length = crate::grid_dialogs::active_unit(&ui).unit();
        let d = ui.app.documents.active().unwrap().design();
        let all = drawn(d, k, length);
        assert_eq!(all[0].text, "20°");
        let turns: Vec<f64> = all[0]
            .lines
            .iter()
            .filter(|l| l.iter().all(|p| (p[0].hypot(p[1]) - 2.).abs() < 1e-9))
            .flatten()
            .map(|p| p[1].atan2(p[0]).to_degrees())
            .collect();
        let low = turns.iter().copied().fold(f64::MAX, f64::min);
        let high = turns.iter().copied().fold(f64::MIN, f64::max);
        assert!(
            low.abs() < 1e-6 && (high - 20.).abs() < 1e-6,
            "{low} {high}"
        );
    }

    #[test]
    fn a_radius_the_circle_cannot_have_is_refused() {
        let mut ui = Shell::new(Application::start(None));
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.edit_sketch_entry(k).unwrap();
        let c = d.add_sketch_circle(k, [0.; 3], 1.).unwrap();
        let radius = d
            .add_sketch_dimension_between(
                k,
                SketchDimensionInput::Radial {
                    curve: c,
                    text: [2., 2., 0.],
                },
                "",
            )
            .unwrap();
        ui.sync_sketch();
        ui.apply_dimension(radius, "12").unwrap();
        let steps = |ui: &Shell| {
            let d = ui.app.documents.active().unwrap().design();
            (
                d.undo_labels().len(),
                d.parameter_expression(radius).unwrap(),
                d.sketch_shapes(k).unwrap().curves,
            )
        };
        let before = steps(&ui);
        for wrong in ["0", "-5", "0 mm"] {
            assert!(ui.apply_dimension(radius, wrong).is_err(), "{wrong}");
            assert_eq!(steps(&ui), before);
        }
        // Nor does a fixed circle take another one.
        ui.app
            .documents
            .active_mut()
            .unwrap()
            .design_mut()
            .set_sketch_item_fixed(k, cw_design::sketch_geometry::SketchItem::Curve(c), true)
            .unwrap();
        let before = steps(&ui);
        assert!(ui.apply_dimension(radius, "15").is_err());
        assert_eq!(steps(&ui), before);
    }

    #[test]
    fn selected_constraints_and_dimensions_are_deleted_in_one_step() {
        use crate::selection::{EntityRef, Selection};
        use cw_design::sketch_geometry::SketchConstraint;
        let mut ui = Shell::new(Application::start(None));
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.edit_sketch_entry(k).unwrap();
        let a = d.add_sketch_line(k, [0.; 3], [4., 0., 0.]).unwrap();
        let b = d.add_sketch_line(k, [0., 2., 0.], [4., 2., 0.]).unwrap();
        d.add_sketch_constraint(k, SketchConstraint::Horizontal(a))
            .unwrap();
        d.add_sketch_constraint(k, SketchConstraint::Parallel(a, b))
            .unwrap();
        let width = d
            .add_sketch_dimension_between(
                k,
                SketchDimensionInput::Distance {
                    points: [SketchPointRef::Start(a), SketchPointRef::End(a)],
                    axis: SketchDistanceAxis::Aligned,
                    text: [2., -1., 0.],
                },
                "",
            )
            .unwrap();
        ui.sync_sketch();
        let doc = ui.app.documents.active_mut().unwrap();
        assert_eq!(
            symbols(doc.design(), k),
            [
                ("ConstraintHorizontal", [2., 0.]),
                ("ConstraintParallel", [2., 2.])
            ]
        );
        let steps = doc.design().undo_labels().len();
        for id in [
            mark_id("constraint", k, "0"),
            mark_id("dimension", k, &format!("{width:?}")),
        ] {
            doc.selection.add(Selection::new(
                EntityRef::new("SketchConstraints", id),
                None,
            ));
        }
        assert!(ui.delete_selected_curves());
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        assert_eq!(d.sketch_constraints(k).unwrap().len(), 1);
        assert!(d.sketch_dimensions(k).unwrap().is_empty());
        assert!(d.parameter_expression(width).is_err());
        assert_eq!(d.undo_labels().len(), steps + 1);
        assert!(d.undo().unwrap());
        assert_eq!(d.sketch_constraints(k).unwrap().len(), 2);
        assert_eq!(d.sketch_dimensions(k).unwrap().len(), 1);
    }
}
