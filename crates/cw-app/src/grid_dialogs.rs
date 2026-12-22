//! The Grid Settings and Set Increments command dialogs (navigation bar → Grid and Snaps),
//! shown in the command dialog palette at the right of the canvas with OK and Cancel.
//!
//! Grid Settings: Adaptive or Fixed; for the fixed grid the Major Grid Spacing (a length, at
//! least zero) and the Minor Subdivisions (a whole number, at least one); and Reference
//! Numbers. Set Increments: Adaptive or Fixed; for fixed increments the Linear Increments
//! (a length) and the Rotation Increments (an angle).

use eframe::egui;

use crate::canvas::CanvasSettings;
use crate::shell::Shell;

/// The values a grid dialog edits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridValues {
    /// Adaptive (true) or fixed.
    pub adaptive_grid: bool,
    /// Major Grid Spacing, mm.
    pub spacing_mm: f64,
    /// Minor Subdivisions.
    pub subdivisions: u32,
    /// Reference Numbers.
    pub reference_numbers: bool,
    /// Fixed increments.
    pub fixed_increments: bool,
    /// Linear Increments, mm.
    pub linear_mm: f64,
    /// Rotation Increments, degrees.
    pub rotation_deg: f64,
}

impl GridValues {
    /// The current settings.
    #[must_use]
    pub const fn of(c: &CanvasSettings) -> Self {
        Self {
            adaptive_grid: c.adaptive_grid,
            spacing_mm: c.grid_spacing_mm,
            subdivisions: c.grid_subdivisions,
            reference_numbers: c.grid_reference_numbers,
            fixed_increments: c.fixed_increments,
            linear_mm: c.linear_increment_mm,
            rotation_deg: c.rotation_increment_deg,
        }
    }

    /// Whether OK may be pressed.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.spacing_mm >= 0.0
            && self.subdivisions >= 1
            && self.linear_mm > 0.0
            && self.rotation_deg > 0.0
    }

    /// Writes the values into the settings.
    pub const fn apply(&self, c: &mut CanvasSettings) {
        c.adaptive_grid = self.adaptive_grid;
        c.grid_spacing_mm = self.spacing_mm;
        c.grid_subdivisions = self.subdivisions;
        c.grid_reference_numbers = self.reference_numbers;
        c.fixed_increments = self.fixed_increments;
        c.linear_increment_mm = self.linear_mm;
        c.rotation_increment_deg = self.rotation_deg;
    }
}

/// A grid dialog while open.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GridDialog {
    /// Grid Settings.
    Grid(GridValues),
    /// Set Increments.
    Increments(GridValues),
}

fn row(ui: &mut egui::Ui, label: &str, add: impl FnOnce(&mut egui::Ui)) {
    ui.label(label);
    add(ui);
    ui.end_row();
}

fn adaptive_or_fixed(ui: &mut egui::Ui, adaptive: &mut bool) {
    row(ui, "Adaptive", |ui| {
        if ui.radio(*adaptive, "").clicked() {
            *adaptive = true;
        }
    });
    row(ui, "Fixed", |ui| {
        if ui.radio(!*adaptive, "").clicked() {
            *adaptive = false;
        }
    });
}

impl Shell {
    /// Draws the open grid dialog.
    pub(crate) fn grid_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.grid_dialog.take() else {
            return;
        };
        let (title_id, values) = match &mut dialog {
            GridDialog::Grid(v) => ("DefineGridCmd", v),
            GridDialog::Increments(v) => ("SetSnapValueCmd", v),
        };
        let grid = title_id == "DefineGridCmd";
        let title = crate::labels::label(title_id).to_uppercase();
        let mut ok = false;
        let mut cancel = false;
        egui::Window::new(egui::RichText::new(title).size(11.0))
            .id(egui::Id::unique("grid-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("grid-dialog-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        if grid {
                            adaptive_or_fixed(ui, &mut values.adaptive_grid);
                            let fixed = !values.adaptive_grid;
                            row(ui, "Major Grid Spacing", |ui| {
                                ui.add_enabled(
                                    fixed,
                                    egui::DragValue::new(&mut values.spacing_mm)
                                        .range(0.0..=f64::MAX)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Minor Subdivisions", |ui| {
                                ui.add_enabled(
                                    fixed,
                                    egui::DragValue::new(&mut values.subdivisions)
                                        .range(1..=u32::MAX),
                                );
                            });
                            row(ui, "Reference Numbers", |ui| {
                                ui.checkbox(&mut values.reference_numbers, "");
                            });
                        } else {
                            let mut adaptive = !values.fixed_increments;
                            adaptive_or_fixed(ui, &mut adaptive);
                            values.fixed_increments = !adaptive;
                            let fixed = values.fixed_increments;
                            row(ui, "Linear Increments", |ui| {
                                ui.add_enabled(
                                    fixed,
                                    egui::DragValue::new(&mut values.linear_mm)
                                        .range(f64::MIN_POSITIVE..=f64::MAX)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Rotation Increments", |ui| {
                                ui.add_enabled(
                                    fixed,
                                    egui::DragValue::new(&mut values.rotation_deg)
                                        .range(f64::MIN_POSITIVE..=360.0)
                                        .suffix(" deg"),
                                );
                            });
                        }
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("Cancel").clicked() {
                        cancel = true;
                    }
                    if ui
                        .add_enabled(values.is_valid(), egui::Button::new("OK"))
                        .clicked()
                    {
                        ok = true;
                    }
                });
            });
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        }
        if ok {
            values.apply(&mut self.canvas);
        } else if !cancel {
            self.grid_dialog = Some(dialog);
        }
    }
}
