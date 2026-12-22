//! The Ground Plane Offset command dialog (navigation bar → Display Settings): Adaptive,
//! or a fixed Offset of the ground plane below the model, in the active design's length
//! unit, shown in the command dialog palette with OK and Cancel.

use eframe::egui;

use crate::shell::Shell;

/// The ground plane placement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundPlane {
    /// The ground follows the bottom of the model.
    pub adaptive: bool,
    /// The fixed offset below the origin (cm, internal length).
    pub offset_cm: f64,
}

impl Default for GroundPlane {
    fn default() -> Self {
        Self {
            adaptive: true,
            offset_cm: 0.0,
        }
    }
}

impl Shell {
    /// Draws Ground Plane Offset while open.
    pub(crate) fn ground_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.ground_dialog.take() else {
            return;
        };
        let unit = crate::grid_dialogs::active_unit(self);
        let complex = unit.unit();
        let one = complex.to_internal(1.0);
        let mut shown = if one > 0.0 {
            dialog.offset_cm / one
        } else {
            dialog.offset_cm
        };
        let title = crate::labels::label("GroundPlaneOffsetCommand").to_uppercase();
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(egui::RichText::new(title).size(11.0))
            .id(egui::Id::unique("ground-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("ground-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        ui.label("Adaptive");
                        ui.checkbox(&mut dialog.adaptive, "");
                        ui.end_row();
                        ui.label("Offset");
                        ui.add_enabled(
                            !dialog.adaptive,
                            egui::DragValue::new(&mut shown).suffix(format!(" {complex}")),
                        );
                        ui.end_row();
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel |= ui.button("Cancel").clicked();
                    ok |= ui.button("OK").clicked();
                });
            });
        dialog.offset_cm = shown * one;
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        }
        if ok {
            self.ground_plane = dialog;
        } else if !cancel {
            self.ground_dialog = Some(dialog);
        }
    }
}
