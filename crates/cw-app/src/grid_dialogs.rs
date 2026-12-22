//! The Grid Settings and Set Increments command dialogs (navigation bar → Grid and Snaps),
//! shown in the command dialog palette at the right of the canvas with OK and Cancel.
//!
//! Grid Settings: Adaptive or Fixed; for the fixed grid the Major Grid Spacing (a length, at
//! least zero) and the Minor Subdivisions (a whole number, at least one); and Reference
//! Numbers. Set Increments: Adaptive or Fixed; for fixed increments the Linear Increments
//! (a length) and the Rotation Increments (an angle). Lengths show in the active design's
//! unit; the settings are kept in the preferences for each unit.

use eframe::egui;

use crate::preferences::GridPreferences;
use crate::shell::Shell;
use cw_units::DistanceUnits;

/// The values a grid dialog edits, lengths in the active design's unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridValues {
    /// The length unit the values are in.
    pub unit: DistanceUnits,
    /// Adaptive (true) or fixed.
    pub adaptive_grid: bool,
    /// Major Grid Spacing.
    pub spacing: f64,
    /// Minor Subdivisions.
    pub subdivisions: u32,
    /// Reference Numbers.
    pub reference_numbers: bool,
    /// Fixed increments.
    pub fixed_increments: bool,
    /// Linear Increments.
    pub linear: f64,
    /// Rotation Increments, degrees.
    pub rotation_deg: f64,
}

impl GridValues {
    /// The current settings in `unit`.
    #[must_use]
    pub fn of(g: &GridPreferences, unit: DistanceUnits) -> Self {
        Self {
            unit,
            adaptive_grid: g.adaptive_grid,
            spacing: g.spacing(unit),
            subdivisions: g.subdivisions(unit),
            reference_numbers: g.reference_numbers,
            fixed_increments: g.fixed_increments,
            linear: g.distance_increment(unit),
            rotation_deg: g.angle_increment,
        }
    }

    /// Whether OK may be pressed.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.spacing >= 0.0
            && self.subdivisions >= 1
            && self.linear > 0.0
            && self.rotation_deg > 0.0
    }

    /// Writes the values into the settings.
    pub fn apply(&self, g: &mut GridPreferences) {
        g.adaptive_grid = self.adaptive_grid;
        g.set_fixed_grid(self.unit, self.spacing, self.subdivisions);
        g.reference_numbers = self.reference_numbers;
        g.fixed_increments = self.fixed_increments;
        g.set_distance_increment(self.unit, self.linear);
        g.angle_increment = self.rotation_deg;
    }
}

/// The active design's length unit (millimetre with no design).
#[must_use]
pub fn active_unit(shell: &Shell) -> DistanceUnits {
    shell
        .app
        .documents
        .active()
        .map_or(DistanceUnits::Millimeter, |d| {
            d.design().distance_display_units()
        })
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
        let suffix = format!(" {}", values.unit.unit());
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
                                    egui::DragValue::new(&mut values.spacing)
                                        .range(0.0..=f64::MAX)
                                        .suffix(suffix.as_str()),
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
                                    egui::DragValue::new(&mut values.linear)
                                        .range(f64::MIN_POSITIVE..=f64::MAX)
                                        .suffix(suffix.as_str()),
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
            values.apply(&mut self.app.preferences.grid);
        } else if !cancel {
            self.grid_dialog = Some(dialog);
        }
    }
}
