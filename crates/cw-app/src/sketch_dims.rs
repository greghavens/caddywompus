//! The dimensions of the open sketch in the canvas: each one's value at its text position
//! with the lines that show what it measures, and Edit Dimension, a double-click on the
//! value that types a new expression for the dimension's parameter.

use std::collections::BTreeMap;

use cw_design::geometry::SketchCurve;
use cw_design::sketch_geometry::{DimensionKind, DimensionOrientations};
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
                    (shown, lines)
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

impl Shell {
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
        let mut open = None;
        for d in drawn(doc.design(), sketch, length) {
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
            }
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
        design
            .set_parameter_expression(parameter, &text)
            .map(drop)
            .map_err(message)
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
}
