//! Commands that act on the design through `cw-design`: Offset Plane and Midplane in the
//! command dialog palette, and the one-step commands Compute All, New Component, Rigid
//! Group, Capture Position and Revert Position. Each change is one undo step of the
//! design.

use cw_design::construction::ConstructionEntity;
use cw_design::construction::ConstructionKey;
use cw_design::types::IDENTITY;
use cw_design::{DesignError, ErrorCode, ValueInput};
use eframe::egui;

use crate::shell::Shell;
use crate::viewport::{self, Source};

/// An open Offset Plane or Midplane dialog.
#[derive(Clone, Debug, PartialEq)]
pub enum DesignDialog {
    /// Offset Plane: the distance as typed (an expression in the design's length unit).
    OffsetPlane {
        /// The Distance field.
        distance: String,
    },
    /// Midplane.
    Midplane,
}

/// The commands this module runs.
pub const IDS: [&str; 7] = [
    "ConstructionPlaneOffsetFromPlaneCommand",
    "ConstructionMidPlaneCommand",
    "FusionComputeAllCommand",
    "FusionCreateNewComponentCommand",
    "RigidGroupCmd",
    "SnapshotCmd",
    "AsBuiltPositionsCmd",
];

impl Shell {
    /// Runs the command `id` when it is one of [`IDS`]; returns whether it was.
    pub(crate) fn run_design_command(&mut self, id: &str) -> bool {
        if !IDS.contains(&id) {
            return false;
        }
        let label = crate::labels::label(id);
        let Some(doc) = self.app.documents.active_mut() else {
            return true;
        };
        let design = doc.design_mut();
        let result: Result<(), String> = match id {
            "ConstructionPlaneOffsetFromPlaneCommand" => {
                self.design_dialog = Some(DesignDialog::OffsetPlane {
                    distance: "0".to_owned(),
                });
                Ok(())
            }
            "ConstructionMidPlaneCommand" => {
                self.design_dialog = Some(DesignDialog::Midplane);
                Ok(())
            }
            "FusionComputeAllCommand" => design
                .compute_all()
                .map(|_| ())
                .map_err(|e| e.message().to_owned()),
            "FusionCreateNewComponentCommand" => {
                let parent = design.active_component();
                design
                    .add_new_component(parent, IDENTITY)
                    .map(|_| ())
                    .map_err(|e| e.message().to_owned())
            }
            "RigidGroupCmd" => {
                let parent = design.active_component();
                let picked = selected_occurrences(self);
                let Some(doc) = self.app.documents.active_mut() else {
                    return true;
                };
                doc.design_mut()
                    .add_rigid_group(parent, Some(&picked), false)
                    .map(|_| ())
                    .map_err(|e| e.message().to_owned())
            }
            "SnapshotCmd" => design
                .add_snapshot()
                .map(|_| ())
                .map_err(|e| e.message().to_owned()),
            "AsBuiltPositionsCmd" => design
                .revert_pending_snapshot()
                .map(|_| ())
                .map_err(|e| e.message().to_owned()),
            _ => Ok(()),
        };
        if let Err(message) = result {
            self.status = format!("{label}: {message}");
        }
        true
    }

    /// Draws the open Offset Plane or Midplane dialog in the command dialog palette.
    pub(crate) fn design_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.design_dialog.take() else {
            return;
        };
        let planes = selected_constructions(self);
        let title = crate::labels::label(match &dialog {
            DesignDialog::OffsetPlane { .. } => "ConstructionPlaneOffsetFromPlaneCommand",
            DesignDialog::Midplane => "ConstructionMidPlaneCommand",
        });
        let heading = self.dialog_heading(&title);
        let unit = crate::grid_dialogs::active_unit(self).unit();
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(egui::RichText::new(heading).size(11.0))
            .id(egui::Id::unique("design-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("design-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| match &mut dialog {
                        DesignDialog::OffsetPlane { distance } => {
                            ui.label("Plane");
                            ui.label(selection_text(planes.len()));
                            ui.end_row();
                            ui.label("Extent");
                            ui.label("Distance");
                            ui.end_row();
                            ui.label("Distance");
                            ui.horizontal(|ui| {
                                ui.text_edit_singleline(distance);
                                ui.label(unit.to_string());
                            });
                            ui.end_row();
                        }
                        DesignDialog::Midplane => {
                            ui.label("Plane");
                            ui.label(selection_text(planes.len()));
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
            self.design_dialog = Some(dialog);
            return;
        }
        if let Err(message) = self.apply_design_dialog(&dialog) {
            self.status = format!("{title}: {message}");
            self.design_dialog = Some(dialog);
        }
    }

    /// Applies an Offset Plane or Midplane dialog to the selected planes; the selection
    /// clears when it succeeds. While a plane is being edited the dialog changes it.
    pub(crate) fn apply_design_dialog(&mut self, dialog: &DesignDialog) -> Result<(), String> {
        let planes = selected_constructions(self);
        let unit = crate::grid_dialogs::active_unit(self).unit().to_string();
        let doc = self
            .app
            .documents
            .active_mut()
            .ok_or_else(|| "no design is open".to_owned())?;
        doc.design_mut().redefine_feature(&[], |design| {
            let root = design.active_component();
            design
                .create_construction_plane_input(root, None)
                .and_then(|mut input| {
                    match dialog {
                        DesignDialog::OffsetPlane { distance } => {
                            let plane = planes.first().cloned().ok_or_else(missing_plane)?;
                            let text = if distance.trim().parse::<f64>().is_ok() {
                                format!("{} {unit}", distance.trim())
                            } else {
                                distance.trim().to_owned()
                            };
                            input.set_by_offset(
                                design,
                                &ConstructionEntity::Construction(plane),
                                &ValueInput::Expression(text),
                            )?;
                        }
                        DesignDialog::Midplane => {
                            let (Some(a), Some(b)) = (planes.first(), planes.get(1)) else {
                                return Err(missing_plane());
                            };
                            input.set_by_two_planes(
                                design,
                                &ConstructionEntity::Construction(a.clone()),
                                &ConstructionEntity::Construction(b.clone()),
                            )?;
                        }
                    }
                    design.add_construction_plane(&input)
                })
                .map(drop)
                .map_err(|e| e.message().to_owned())
        })?;
        doc.selection.clear();
        Ok(())
    }
}

fn missing_plane() -> DesignError {
    DesignError::new(ErrorCode::BadApiCall, "Select a plane")
}

fn selection_text(n: usize) -> String {
    if n == 0 {
        "Select".to_owned()
    } else {
        format!("{n} selected")
    }
}

/// The selected construction planes, axes and points of the active design, in selection
/// order.
fn selected_constructions(shell: &Shell) -> Vec<ConstructionKey> {
    let Some(doc) = shell.app.documents.active() else {
        return Vec::new();
    };
    let prims = viewport::construction_scene(doc.design());
    doc.selection
        .iter()
        .filter_map(|s| {
            prims
                .iter()
                .find(|p| p.entity.as_ref().is_some_and(|e| e.id() == s.entity.id()))
                .and_then(|p| match &p.source {
                    Source::Construction(k) => Some(k.clone()),
                    _ => None,
                })
        })
        .collect()
}

/// The selected occurrences of the active design.
fn selected_occurrences(shell: &Shell) -> Vec<cw_design::OccurrencePath> {
    shell
        .selected_nodes()
        .into_iter()
        .filter_map(|n| match n.kind {
            crate::browser::NodeKind::Occurrence(p) => Some(p),
            _ => None,
        })
        .collect()
}
