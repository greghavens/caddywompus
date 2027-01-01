//! Revolve, Shell, Move/Copy, Scale and Remove: the commands that make or change bodies
//! through the feature layer's revolve and shell and the kernel's transform.

use cw_design::geometry::{BodyOperation, PipeSection};
use eframe::egui;

use crate::shell::Shell;
use cw_design::RevolveAxisInput;

/// The commands this module runs.
pub const IDS: [&str; 8] = [
    "Sweep",
    "PrimitivePipe",
    "SolidLoft",
    "Revolve",
    "FusionShellBodyCommand",
    "FusionMoveCommand",
    "ModifyScale",
    "SoftDeleteCommand",
];

/// How Move/Copy moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MoveType {
    /// Along X, Y and Z.
    Translate,
    /// About an axis.
    Rotate,
}

/// An open body command.
#[derive(Clone, Debug, PartialEq)]
pub enum BodyDialog {
    /// Sweep one closed section along the selected path.
    Sweep {
        /// The taper angle.
        taper: String,
        /// The twist angle.
        twist: String,
        /// The body operation.
        operation: BodyOperation,
    },
    /// A pipe along the selected sketch curves.
    Pipe {
        /// Standard section shape.
        section: PipeSection,
        /// The outer size.
        size: String,
        /// Whether to cut a bore.
        hollow: bool,
        /// The wall thickness.
        wall: String,
        /// The body operation.
        operation: BodyOperation,
    },
    /// Loft through the active profile selection in pick order.
    Loft {
        /// The body operation.
        operation: BodyOperation,
    },
    /// Revolve.
    Revolve {
        /// The Angle field.
        angle: String,
        /// The Operation.
        operation: BodyOperation,
    },
    /// Shell.
    Shell {
        /// The Inside Thickness field.
        thickness: String,
    },
    /// Move/Copy.
    Move {
        /// The Move Type.
        kind: MoveType,
        /// The X, Y and Z Distance fields.
        distance: [String; 3],
        /// The Angle field.
        angle: String,
        /// Create Copy.
        copy: bool,
    },
    /// Scale.
    Scale {
        /// The Scale Factor field.
        factor: String,
    },
}

fn operation_label(op: BodyOperation) -> &'static str {
    match op {
        BodyOperation::Join => "Join",
        BodyOperation::Cut => "Cut",
        BodyOperation::Intersect => "Intersect",
        BodyOperation::NewBody => "New Body",
    }
}

fn operation_row(ui: &mut egui::Ui, id: &str, operation: &mut BodyOperation) {
    ui.label("Operation");
    egui::ComboBox::from_id_salt(id)
        .selected_text(operation_label(*operation))
        .show_ui(ui, |ui| {
            for op in [
                BodyOperation::Join,
                BodyOperation::Cut,
                BodyOperation::Intersect,
                BodyOperation::NewBody,
            ] {
                ui.selectable_value(operation, op, operation_label(op));
            }
        });
    ui.end_row();
}

/// The row-major transform turning `angle` (rad) about the axis through `o` along `d`.
fn rotation(o: [f64; 3], d: [f64; 3], angle: f64) -> Option<[f64; 16]> {
    let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if l <= 1e-12 {
        return None;
    }
    let (x, y, z) = (d[0] / l, d[1] / l, d[2] / l);
    let (s, c) = angle.sin_cos();
    let t = 1.0 - c;
    let r = [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ];
    let mut m = [0.0; 16];
    for i in 0..3 {
        for j in 0..3 {
            m[i * 4 + j] = r[i][j];
        }
        m[i * 4 + 3] = o[i] - (r[i][0] * o[0] + r[i][1] * o[1] + r[i][2] * o[2]);
    }
    m[15] = 1.0;
    Some(m)
}

/// The Move Type, distances, angle and axis that give a move's transform.
#[allow(clippy::type_complexity)]
pub(crate) fn move_fields(
    m: &[f64; 16],
    unit: cw_units::ComplexUnit,
) -> (MoveType, [String; 3], String, Option<([f64; 3], [f64; 3])>) {
    let turned =
        (0..3).any(|i| (0..3).any(|j| (m[4 * i + j] - f64::from(u8::from(i == j))).abs() > 1e-12));
    let shift = [m[3], m[7], m[11]];
    let zero = ["0", "0", "0"].map(str::to_owned);
    if !turned {
        return (
            MoveType::Translate,
            shift.map(|v| {
                // To 15 digits, which drops the last-bit noise of the unit conversion.
                format!("{:.14e}", unit.from_internal(v))
                    .parse::<f64>()
                    .unwrap_or(0.0)
                    .to_string()
            }),
            "0 deg".to_owned(),
            None,
        );
    }
    let cos = ((m[0] + m[5] + m[10] - 1.0) / 2.0).clamp(-1.0, 1.0);
    let twist = [m[9] - m[6], m[2] - m[8], m[4] - m[1]];
    let l = twist.iter().map(|v| v * v).sum::<f64>().sqrt();
    let axis = if l > 1e-9 {
        twist.map(|v| v / l)
    } else {
        // Half a turn: the axis is the column of (R + 1) that is longest.
        let column = (0..3)
            .max_by(|a, b| m[5 * a].total_cmp(&m[5 * b]))
            .unwrap_or(2);
        let v: [f64; 3] =
            std::array::from_fn(|i| m[4 * i + column] + f64::from(u8::from(i == column)));
        let l = v.iter().map(|c| c * c).sum::<f64>().sqrt();
        v.map(|c| c / l)
    };
    let angle = l.atan2(2.0 * cos);
    // The axis point nearest the origin: half the shift, and its turn by a quarter about
    // the axis scaled by the half angle's cotangent.
    let half = (angle / 2.0).tan();
    let across = [
        axis[1] * shift[2] - axis[2] * shift[1],
        axis[2] * shift[0] - axis[0] * shift[2],
        axis[0] * shift[1] - axis[1] * shift[0],
    ];
    let origin = std::array::from_fn(|i| 0.5 * (shift[i] + across[i] / half));
    (
        MoveType::Rotate,
        zero,
        format!("{} deg", angle.to_degrees()),
        Some((origin, axis)),
    )
}

impl Shell {
    /// Runs the command `id` when it is one of [`IDS`]; returns whether it was.
    pub(crate) fn run_body_command(&mut self, id: &str) -> bool {
        if !IDS.contains(&id) {
            return false;
        }
        match id {
            "Sweep" | "PrimitivePipe" | "Revolve" | "SolidLoft" => {
                let has_bodies = self
                    .app
                    .documents
                    .active()
                    .is_some_and(|d| !d.design().solid_bodies().is_empty());
                let operation = if has_bodies {
                    BodyOperation::Join
                } else {
                    BodyOperation::NewBody
                };
                self.body_dialog = Some(match id {
                    "Sweep" => BodyDialog::Sweep {
                        operation,
                        taper: "0 deg".into(),
                        twist: "0 deg".into(),
                    },
                    "PrimitivePipe" => BodyDialog::Pipe {
                        operation,
                        section: PipeSection::Circular,
                        size: "10 mm".into(),
                        hollow: false,
                        wall: "1 mm".into(),
                    },
                    "SolidLoft" => BodyDialog::Loft { operation },
                    _ => BodyDialog::Revolve {
                        angle: "360 deg".into(),
                        operation,
                    },
                });
            }
            "FusionShellBodyCommand" => {
                self.body_dialog = Some(BodyDialog::Shell {
                    thickness: "0".to_owned(),
                });
            }
            "FusionMoveCommand" => {
                self.body_dialog = Some(BodyDialog::Move {
                    kind: MoveType::Translate,
                    distance: ["0".to_owned(), "0".to_owned(), "0".to_owned()],
                    angle: "0 deg".to_owned(),
                    copy: false,
                });
            }
            "ModifyScale" => {
                self.body_dialog = Some(BodyDialog::Scale {
                    factor: "1".to_owned(),
                });
            }
            _ => {
                let bodies = self.selected_bodies();
                if bodies.is_empty() {
                    self.status = "Remove: select bodies".to_owned();
                } else if let Some(doc) = self.app.documents.active_mut() {
                    match doc.design_mut().add_remove_bodies(&bodies) {
                        Ok(_) => {
                            doc.selection.clear();
                        }
                        Err(e) => self.status = format!("Remove: {}", e.message()),
                    }
                }
            }
        }
        true
    }

    /// Keep the sketch reference so a timeline rebuild follows its axis.
    fn picked_axis(&self) -> Option<RevolveAxisInput> {
        if let Some((o, v)) = self.selected_axis() {
            return Some(RevolveAxisInput::Fixed(o, v));
        }
        let design = self.app.documents.active()?.design();
        self.selected_sketch_path().into_iter().find_map(|(k, i)| {
            design
                .sketch_line_axis(k, i)
                .ok()
                .map(|_| RevolveAxisInput::Line(k, i))
        })
    }

    /// The selected body vertex, or the design origin.
    fn picked_point(&mut self) -> [f64; 3] {
        let meshes = self.selectable_meshes();
        let Some(doc) = self.app.documents.active() else {
            return [0.0; 3];
        };
        doc.selection
            .iter()
            .find_map(|s| {
                if let Some(point) = self.stored_point(s) {
                    return Some(point);
                }
                let rest = s.entity.id().strip_prefix("vertex:")?;
                let mut parts = rest.split(':').filter_map(|v| v.parse::<usize>().ok());
                let (b, v) = (parts.next()?, parts.next()?);
                (0..meshes.vertices.len())
                    .find(|k| meshes.vertex_bodies[*k] == b && meshes.vertex_ids[*k] == v)
                    .map(|k| {
                        let p = meshes.vertices[k];
                        [p.x, p.y, p.z]
                    })
            })
            .or(self.held_point())
            .unwrap_or([0.0; 3])
    }

    /// Body slot and face slot, including browser selections without a pick point.
    fn opening_faces(&self) -> Vec<(usize, usize)> {
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        doc.selection
            .iter()
            .filter_map(|sel| {
                let (owner, face) = sel.entity.id().strip_prefix("face:")?.split_once(':')?;
                Some((owner.parse().ok()?, face.parse().ok()?))
            })
            .collect()
    }

    /// Draws the open body command's dialog.
    pub(crate) fn body_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.body_dialog.take() else {
            return;
        };
        let id = match dialog {
            BodyDialog::Pipe { .. } => "PrimitivePipe",
            BodyDialog::Sweep { .. } => "Sweep",
            BodyDialog::Loft { .. } => "SolidLoft",
            BodyDialog::Revolve { .. } => "Revolve",
            BodyDialog::Shell { .. } => "FusionShellBodyCommand",
            BodyDialog::Move { .. } => "FusionMoveCommand",
            BodyDialog::Scale { .. } => "ModifyScale",
        };
        let title = crate::labels::label(id);
        let heading = self.dialog_heading(&title);
        let unit = crate::grid_dialogs::active_unit(self).unit().to_string();
        let paths = if matches!(dialog, BodyDialog::Pipe { .. } | BodyDialog::Sweep { .. }) {
            self.selected_sketch_path().len()
        } else {
            0
        };
        let profiles = self.selected_profiles().len();
        let bodies = self.selected_bodies().len();
        let faces = self.opening_faces().len();
        let axis = self.picked_axis().is_some();
        let picked = |n: usize| {
            if n == 0 {
                "Select".to_owned()
            } else {
                format!("{n} selected")
            }
        };
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(egui::RichText::new(heading).size(11.0))
            .id(egui::Id::unique("body-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("body-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| match &mut dialog {
                        BodyDialog::Sweep {
                            operation,
                            taper,
                            twist,
                        } => {
                            ui.label("Profile");
                            ui.label(picked(profiles));
                            ui.end_row();
                            ui.label("Path");
                            ui.label(picked(paths));
                            ui.end_row();
                            ui.label("Taper Angle");
                            ui.text_edit_singleline(taper);
                            ui.end_row();
                            ui.label("Twist Angle");
                            ui.text_edit_singleline(twist);
                            ui.end_row();
                            operation_row(ui, id, operation);
                        }
                        BodyDialog::Pipe {
                            operation,
                            section,
                            size,
                            hollow,
                            wall,
                        } => {
                            ui.label("Path");
                            ui.label(picked(paths));
                            ui.end_row();
                            ui.label("Section");
                            egui::ComboBox::from_id_salt("pipe-section")
                                .selected_text(match section {
                                    PipeSection::Circular => "Circular",
                                    PipeSection::Square => "Square",
                                    PipeSection::Triangular => "Triangular",
                                })
                                .show_ui(ui, |ui| {
                                    ui.selectable_value(section, PipeSection::Circular, "Circular");
                                    ui.selectable_value(section, PipeSection::Square, "Square");
                                    ui.selectable_value(
                                        section,
                                        PipeSection::Triangular,
                                        "Triangular",
                                    );
                                });
                            ui.end_row();
                            ui.label("Section Size");
                            ui.text_edit_singleline(size);
                            ui.end_row();
                            ui.label("Hollow");
                            ui.checkbox(hollow, "");
                            ui.end_row();
                            if *hollow {
                                ui.label("Section Thickness");
                                ui.text_edit_singleline(wall);
                                ui.end_row();
                            }
                            operation_row(ui, id, operation);
                        }
                        BodyDialog::Revolve { angle, operation } => {
                            ui.label("Profile");
                            ui.label(picked(profiles));
                            ui.end_row();
                            ui.label("Axis");
                            ui.label(picked(usize::from(axis)));
                            ui.end_row();
                            ui.label("Type");
                            ui.label("Angle");
                            ui.end_row();
                            ui.label("Angle");
                            ui.text_edit_singleline(angle);
                            ui.end_row();
                            operation_row(ui, id, operation);
                        }
                        BodyDialog::Loft { operation } => {
                            ui.label("Profiles");
                            ui.label(picked(profiles));
                            ui.end_row();
                            operation_row(ui, id, operation);
                        }
                        BodyDialog::Shell { thickness } => {
                            ui.label("Faces/Body");
                            ui.label(picked(faces.max(bodies)));
                            ui.end_row();
                            ui.label("Inside Thickness");
                            ui.horizontal(|ui| {
                                ui.text_edit_singleline(thickness);
                                ui.label(&unit);
                            });
                            ui.end_row();
                        }
                        BodyDialog::Move {
                            kind,
                            distance,
                            angle,
                            copy,
                        } => {
                            ui.label("Objects");
                            ui.label(picked(bodies));
                            ui.end_row();
                            ui.label("Move Type");
                            ui.horizontal(|ui| {
                                ui.selectable_value(kind, MoveType::Translate, "Translate");
                                ui.selectable_value(kind, MoveType::Rotate, "Rotate");
                            });
                            ui.end_row();
                            match kind {
                                MoveType::Translate => {
                                    for (k, name) in ["X Distance", "Y Distance", "Z Distance"]
                                        .iter()
                                        .enumerate()
                                    {
                                        ui.label(*name);
                                        ui.horizontal(|ui| {
                                            ui.text_edit_singleline(&mut distance[k]);
                                            ui.label(&unit);
                                        });
                                        ui.end_row();
                                    }
                                }
                                MoveType::Rotate => {
                                    ui.label("Axis");
                                    ui.label(picked(usize::from(axis)));
                                    ui.end_row();
                                    ui.label("Angle");
                                    ui.text_edit_singleline(angle);
                                    ui.end_row();
                                }
                            }
                            ui.label("Create Copy");
                            ui.checkbox(copy, "");
                            ui.end_row();
                        }
                        BodyDialog::Scale { factor } => {
                            ui.label("Entities");
                            ui.label(picked(bodies));
                            ui.end_row();
                            ui.label("Scale Type");
                            ui.label("Uniform");
                            ui.end_row();
                            ui.label("Scale Factor");
                            ui.text_edit_singleline(factor);
                            ui.end_row();
                        }
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel |= ui.button("Cancel").clicked();
                    ok |= ui.button("OK").clicked();
                });
            });
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        }
        if cancel {
            return;
        }
        if !ok {
            self.body_dialog = Some(dialog);
            return;
        }
        if let Err(m) = self.apply_body_dialog(&dialog) {
            self.status = format!("{title}: {m}");
            self.body_dialog = Some(dialog);
        }
    }

    /// Applies a body command's dialog to the selection; the selection clears when it
    /// succeeds. While a feature is being edited the dialog changes that feature.
    pub(crate) fn apply_body_dialog(&mut self, dialog: &BodyDialog) -> Result<(), String> {
        if self.is_untouched(dialog) {
            self.abandon_feature_edit();
            return Ok(());
        }
        let unit = crate::grid_dialogs::active_unit(self).unit();
        let with_unit = |t: &str| {
            let t = t.trim();
            if t.parse::<f64>().is_ok() {
                format!("{t} {unit}")
            } else {
                t.to_owned()
            }
        };
        let with_deg = |t: &str| {
            let t = t.trim();
            if t.parse::<f64>().is_ok() {
                format!("{t} deg")
            } else {
                t.to_owned()
            }
        };
        let path = self.selected_sketch_path();
        let profiles = self.selected_profiles();
        let bodies = self.selected_bodies();
        let faces = self.opening_faces();
        let axis = self.picked_axis();
        let point = self.picked_point();
        let keep = self.kept_roles();
        let doc = self
            .app
            .documents
            .active_mut()
            .ok_or_else(|| "no design is open".to_owned())?;
        let design = doc.design_mut();
        let message = |e: cw_design::DesignError| e.message().to_owned();
        design.redefine_feature(&keep, |design| match dialog {
            BodyDialog::Sweep {
                operation,
                taper,
                twist,
            } => {
                let [section] = profiles.as_slice() else {
                    return Err("Select one profile".to_owned());
                };
                design
                    .add_sweep(
                        *section,
                        &path,
                        &with_deg(taper),
                        &with_deg(twist),
                        *operation,
                    )
                    .map(drop)
                    .map_err(message)
            }
            BodyDialog::Pipe {
                operation,
                section,
                size,
                hollow,
                wall,
            } => {
                let thickness = hollow.then(|| with_unit(wall));
                design
                    .add_pipe(
                        &path,
                        *section,
                        &with_unit(size),
                        thickness.as_deref(),
                        *operation,
                    )
                    .map(drop)
                    .map_err(message)
            }
            BodyDialog::Loft { operation } => design
                .add_loft(&profiles, *operation)
                .map(|_| ())
                .map_err(message),
            BodyDialog::Revolve { angle, operation } => {
                if profiles.is_empty() {
                    return Err("Select a profile".to_owned());
                }
                let reference = axis.ok_or_else(|| "Select an axis".to_owned())?;
                for (sketch, i) in profiles {
                    design
                        .add_revolve_about(sketch, i, reference, &with_deg(angle), None, *operation)
                        .map_err(message)?;
                }
                Ok(())
            }
            BodyDialog::Shell { thickness } => {
                let [body] = bodies.as_slice() else {
                    return Err("Select one body or its opening faces".to_owned());
                };
                let slots = faces.iter().map(|&(_, face)| face).collect::<Vec<_>>();
                design
                    .shell_solid_faces(*body, &slots, &with_unit(thickness), "0 cm", true)
                    .map(drop)
                    .map_err(message)
            }
            BodyDialog::Move {
                kind,
                distance,
                angle,
                copy,
            } => {
                if bodies.is_empty() {
                    return Err("Select bodies".to_owned());
                }
                if !*copy {
                    // The distances and the angle become parameters of the move.
                    return match kind {
                        MoveType::Translate => {
                            let by = distance.each_ref().map(|d| with_unit(d));
                            design.translate_bodies(
                                &bodies,
                                by.each_ref().map(|d| d.as_str()),
                                true,
                            )
                        }
                        MoveType::Rotate => design.move_on_axis(
                            &bodies,
                            axis.unwrap_or(RevolveAxisInput::Fixed([0.; 3], [0., 0., 1.])),
                            &with_deg(angle),
                            true,
                        ),
                    }
                    .map(drop)
                    .map_err(message);
                }
                let matrix = match kind {
                    MoveType::Translate => {
                        let mut v = [0.0; 3];
                        for k in 0..3 {
                            v[k] = design
                                .evaluate_expression(&with_unit(&distance[k]), "cm")
                                .map_err(message)?;
                        }
                        let mut m = [0.0; 16];
                        m[0] = 1.0;
                        m[5] = 1.0;
                        m[10] = 1.0;
                        m[15] = 1.0;
                        m[3] = v[0];
                        m[7] = v[1];
                        m[11] = v[2];
                        m
                    }
                    MoveType::Rotate => {
                        let a = design
                            .evaluate_expression(&with_deg(angle), "rad")
                            .map_err(message)?;
                        let (o, d) = match axis {
                            Some(RevolveAxisInput::Fixed(o, v)) => (o, v),
                            Some(RevolveAxisInput::Line(k, i)) => {
                                design.sketch_line_axis(k, i).map_err(message)?
                            }
                            None => ([0.; 3], [0., 0., 1.]),
                        };
                        rotation(o, d, a).ok_or_else(|| "the axis has no direction".to_owned())?
                    }
                };
                design
                    .add_move_bodies(&bodies, matrix, true)
                    .map(drop)
                    .map_err(message)
            }
            BodyDialog::Scale { factor } => {
                if bodies.is_empty() {
                    return Err("Select bodies".to_owned());
                }
                design
                    .add_scale_bodies(&bodies, point, factor)
                    .map(drop)
                    .map_err(message)
            }
        })?;
        doc.selection.clear();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{app::Application, selection::Selection, viewport::Source};
    use cw_design::geometry::SketchPlane;
    #[test]
    fn shell_uses_selected_face_slots_with_no_mouse_position() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        doc.design_mut()
            .add_primitive(
                cw_design::geometry::PrimitiveShape::Box,
                SketchPlane::XY,
                &["4 cm", "4 cm", "4 cm"],
                3,
            )
            .unwrap();
        doc.selection.add(Selection::new(
            crate::selection::EntityRef::new("Faces", "face:0:0"),
            None,
        ));
        ui.apply_body_dialog(&BodyDialog::Shell {
            thickness: "5 mm".into(),
        })
        .unwrap();
        let shapes = ui.app.documents.active().unwrap().design().solid_bodies();
        assert!((shapes[0].volume(1e-6).unwrap() - 32.5).abs() < 1e-5);
    }

    #[test]
    fn revolve_keeps_the_axis_selected_in_the_canvas() {
        let mut shell = Shell::new(Application::start(None));
        let doc = shell.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let base = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(base, [1., 0.], [2., 3.])
            .unwrap();
        let rail = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_line(rail, [0.; 3], [0., 4., 0.]).unwrap();
        for prim in crate::modeling::sketch_scene(doc.design()) {
            if matches!(prim.source,Source::Sketch(k) if k==rail)
                || matches!(prim.source,Source::Profile(k,0) if k==base)
            {
                doc.selection
                    .add(Selection::new(prim.entity.unwrap(), None));
            }
        }
        assert!(shell.run_body_command("Revolve"));
        let dialog = shell.body_dialog.take().unwrap();
        shell.apply_body_dialog(&dialog).unwrap();
        let d = shell.app.documents.active_mut().unwrap().design_mut();
        let volume = d.solid_bodies()[0].volume(1e-6).unwrap();
        assert!((volume - 9. * std::f64::consts::PI).abs() < 1e-6);
        d.delete_sketch_curves(rail, &[0]).unwrap();
        assert!(d.solid_bodies().is_empty());
    }

    #[test]
    fn sweep_and_pipe_use_selected_path_curves() {
        for id in ["Sweep", "PrimitivePipe"] {
            let mut shell = Shell::new(Application::start(None));
            let doc = shell.app.documents.active_mut().unwrap();
            let d = doc.design_mut();
            let base = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
            d.add_sketch_two_point_rectangle(base, [-0.5, -0.5], [0.5, 0.5])
                .unwrap();
            let path = d.add_sketch_on_frame(None, SketchPlane::XZ).unwrap();
            d.add_sketch_line(path, [0.; 3], [0., -2., 0.]).unwrap();
            for prim in crate::modeling::sketch_scene(doc.design()) {
                if matches!(prim.source,Source::Sketch(k) if k==path)
                    || (id == "Sweep" && matches!(prim.source,Source::Profile(k,0) if k==base))
                {
                    doc.selection
                        .add(Selection::new(prim.entity.unwrap(), None));
                }
            }
            assert!(shell.is_available(id));
            assert!(shell.run_body_command(id));
            let mut input = shell.body_dialog.take().unwrap();
            if let BodyDialog::Pipe { section, .. } = &mut input {
                *section = PipeSection::Square;
            }
            shell.apply_body_dialog(&input).unwrap();
            let design = shell.app.documents.active().unwrap().design();
            let body = &design.solid_bodies()[0];
            assert!((body.volume(1e-6).unwrap() - 2.).abs() < 1e-6);
        }
    }
    #[test]
    fn loft_consumes_selected_profiles_in_one_undo_step() {
        let mut shell = Shell::new(Application::start(None));
        let doc = shell.app.documents.active_mut().unwrap();
        for z in [0., 2.] {
            let d = doc.design_mut();
            let key = d
                .add_sketch_on_frame(
                    None,
                    SketchPlane {
                        origin: [0., 0., z],
                        ..SketchPlane::XY
                    },
                )
                .unwrap();
            d.add_sketch_two_point_rectangle(key, [-1., -1.], [1., 1.])
                .unwrap();
            let entity = crate::modeling::sketch_scene(d)
                .into_iter()
                .find(|p| matches!(p.source,Source::Profile(k,0) if k==key))
                .unwrap()
                .entity
                .unwrap();
            doc.selection.add(Selection::new(entity, None));
        }
        assert!(shell.is_available("SolidLoft"));
        assert!(shell.run_body_command("SolidLoft"));
        let dialog = shell.body_dialog.take().unwrap();
        shell.apply_body_dialog(&dialog).unwrap();
        let d = shell.app.documents.active_mut().unwrap().design_mut();
        assert!((d.solid_bodies()[0].volume(1e-6).unwrap() - 8.).abs() < 1e-6);
        d.undo().unwrap();
        assert!(d.solid_bodies().is_empty());
    }
}
