//! Change Parameters: the Parameters dialog. A filter field, then the User Parameters and
//! the Model Parameters (grouped by the feature that created them), each row with its
//! name, unit, expression, value and comment. Typing a new expression and pressing Enter
//! sets it (one undo step); Add User Parameter adds one.

use cw_design::ValueInput;
use cw_design::types::ParamKey;
use eframe::egui;

use crate::shell::Shell;

/// A parameter row: the key, name, unit, expression, value and comment as shown, and
/// the feature that owns it.
type Row = (
    ParamKey,
    String,
    String,
    String,
    String,
    String,
    Option<cw_design::types::EntryKey>,
);

/// The command this module runs.
pub const ID: &str = "ChangeParameterCommand";

/// The open Parameters dialog's state.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ParamsDialog {
    /// The filter text.
    filter: String,
    /// The expressions being edited, by parameter.
    edits: Vec<(ParamKey, String)>,
    /// The new user parameter's fields, while it is being added.
    adding: Option<[String; 4]>,
}

impl Shell {
    /// Opens the Parameters dialog when `id` is [`ID`]; returns whether it was.
    pub(crate) fn run_params_command(&mut self, id: &str) -> bool {
        if id != ID {
            return false;
        }
        self.params_dialog = Some(ParamsDialog::default());
        true
    }

    /// Draws the open Parameters dialog.
    pub(crate) fn params_dialog_window(&mut self, ctx: &egui::Context) {
        let Some(mut dialog) = self.params_dialog.take() else {
            return;
        };
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let design = doc.design();
        let row = |k: ParamKey| {
            (
                k,
                design.parameter_name(k).unwrap_or_default(),
                design.parameter_unit(k).unwrap_or_default(),
                design.parameter_expression(k).unwrap_or_default(),
                design.parameter_text_value(k).unwrap_or_default(),
                design.parameter_comment(k).unwrap_or_default(),
                design.parameter_created_by(k).ok().flatten(),
            )
        };
        let users: Vec<_> = design.user_parameters().into_iter().map(row).collect();
        let models: Vec<_> = design.model_parameters().into_iter().map(row).collect();
        let owner_name = |e: Option<cw_design::types::EntryKey>| {
            e.and_then(|e| design.entry_name(e).ok())
                .unwrap_or_default()
        };
        let filter = dialog.filter.to_lowercase();
        let shown = |name: &str, expr: &str, comment: &str| {
            filter.is_empty()
                || [name, expr, comment]
                    .iter()
                    .any(|t| t.to_lowercase().contains(&filter))
        };
        let mut commit: Option<(ParamKey, String)> = None;
        let mut add: Option<[String; 4]> = None;
        let mut open = true;
        let mut close = false;
        egui::Window::new("Parameters")
            .id(egui::Id::unique("parameters-dialog"))
            .open(&mut open)
            .collapsible(false)
            .resizable(true)
            .default_size([720.0, 420.0])
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut dialog.filter)
                            .hint_text("Filter all parameters"),
                    );
                    if ui.button("Add User Parameter").clicked() && dialog.adding.is_none() {
                        dialog.adding = Some([
                            String::new(),
                            "mm".to_owned(),
                            "1 mm".to_owned(),
                            String::new(),
                        ]);
                    }
                });
                if let Some(fields) = &mut dialog.adding {
                    ui.horizontal(|ui| {
                        for (hint, f) in ["Name", "Unit", "Expression", "Comment"]
                            .iter()
                            .zip(fields.iter_mut())
                        {
                            ui.add(
                                egui::TextEdit::singleline(f)
                                    .hint_text(*hint)
                                    .desired_width(120.0),
                            );
                        }
                        if ui.button("OK").clicked() {
                            add = Some(fields.clone());
                        }
                    });
                }
                ui.separator();
                egui::ScrollArea::vertical().show(ui, |ui| {
                    egui::Grid::new("parameters-grid")
                        .num_columns(6)
                        .striped(true)
                        .spacing([12.0, 4.0])
                        .show(ui, |ui| {
                            for h in [
                                "Parameter",
                                "Name",
                                "Unit",
                                "Expression",
                                "Value",
                                "Comments",
                            ] {
                                ui.strong(h);
                            }
                            ui.end_row();
                            let mut section =
                                |ui: &mut egui::Ui, title: &str, rows: &[Row], by_owner: bool| {
                                    ui.strong(title);
                                    ui.end_row();
                                    let mut last_owner = None;
                                    for (k, name, unit, expr, value, comment, owner) in rows {
                                        if !shown(name, expr, comment) {
                                            continue;
                                        }
                                        let group = if by_owner && last_owner != Some(*owner) {
                                            last_owner = Some(*owner);
                                            owner_name(*owner)
                                        } else {
                                            String::new()
                                        };
                                        ui.label(group);
                                        ui.label(name);
                                        ui.label(unit);
                                        let i = dialog.edits.iter().position(|(e, _)| e == k);
                                        let i = i.unwrap_or_else(|| {
                                            dialog.edits.push((*k, expr.clone()));
                                            dialog.edits.len() - 1
                                        });
                                        let r = ui.add(
                                            egui::TextEdit::singleline(&mut dialog.edits[i].1)
                                                .desired_width(160.0),
                                        );
                                        if r.lost_focus()
                                            && ui.input(|i| i.key_pressed(egui::Key::Enter))
                                            && dialog.edits[i].1 != *expr
                                        {
                                            commit = Some(dialog.edits[i].clone());
                                        }
                                        ui.label(value);
                                        ui.label(comment);
                                        ui.end_row();
                                    }
                                };
                            section(ui, "User Parameters", &users, false);
                            section(ui, "Model Parameters", &models, true);
                        });
                });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    close |= ui.button("OK").clicked();
                });
            });
        if let Some((k, expr)) = commit
            && let Some(doc) = self.app.documents.active_mut()
        {
            match doc.design_mut().set_parameter_expression(k, &expr) {
                Ok(_) => dialog.edits.retain(|(e, _)| *e != k),
                Err(e) => self.status = format!("Parameters: {}", e.message()),
            }
        }
        if let Some([name, unit, expr, comment]) = add
            && let Some(doc) = self.app.documents.active_mut()
        {
            match doc.design_mut().add_user_parameter(
                name.trim(),
                &ValueInput::Expression(expr.trim().to_owned()),
                unit.trim(),
                &comment,
            ) {
                Ok(_) => dialog.adding = None,
                Err(e) => self.status = format!("Add User Parameter: {}", e.message()),
            }
        }
        if open && !close {
            self.params_dialog = Some(dialog);
        }
    }
}
