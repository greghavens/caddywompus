//! The Change Active Units command dialog (browser → Units, and the canvas context list):
//! the active design's Unit System, and for a custom system its Length and Mass, shown in
//! the command dialog palette at the right of the canvas with OK and Cancel.

use cw_units::{DistanceUnits, MassUnits, UnitSystem};
use eframe::egui;

use crate::shell::Shell;

/// The unit systems offered: (system, text).
pub const UNIT_SYSTEMS: [(UnitSystem, &str); 6] = [
    (UnitSystem::MillimeterGram, "Millimeter"),
    (UnitSystem::CentimeterGram, "Centimeter"),
    (UnitSystem::MeterKilogram, "Meter"),
    (UnitSystem::InchOunce, "Inch"),
    (UnitSystem::FootPound, "Foot"),
    (UnitSystem::Custom, "Custom"),
];

/// The custom length units offered.
const LENGTHS: [DistanceUnits; 11] = [
    DistanceUnits::Millimeter,
    DistanceUnits::Centimeter,
    DistanceUnits::Meter,
    DistanceUnits::Inch,
    DistanceUnits::Foot,
    DistanceUnits::Yard,
    DistanceUnits::Micron,
    DistanceUnits::Hectometer,
    DistanceUnits::Mile,
    DistanceUnits::Mil,
    DistanceUnits::NauticalMile,
];

/// The custom mass units offered.
const MASSES: [MassUnits; 6] = [
    MassUnits::Gram,
    MassUnits::Kilogram,
    MassUnits::Pound,
    MassUnits::Ounce,
    MassUnits::Ton,
    MassUnits::Slug,
];

/// The dialog's values while open.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnitsDialog {
    /// Unit System.
    pub system: UnitSystem,
    /// Length (custom).
    pub length: DistanceUnits,
    /// Mass (custom).
    pub mass: MassUnits,
}

impl Shell {
    /// Opens Change Active Units over the active design.
    pub(crate) fn open_units_dialog(&mut self) {
        if let Some(d) = self.app.documents.active() {
            let design = d.design();
            self.units_dialog = Some(UnitsDialog {
                system: design.unit_system(),
                length: design.distance_display_units(),
                mass: design.mass_display_units(),
            });
        }
    }

    /// Draws Change Active Units while open.
    pub(crate) fn units_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.units_dialog.take() else {
            return;
        };
        let title = crate::labels::label("FusionChangeActiveUnitsCommand").to_uppercase();
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(egui::RichText::new(title).size(11.0))
            .id(egui::Id::unique("units-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("units-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        ui.label("Unit System");
                        let shown = UNIT_SYSTEMS
                            .iter()
                            .find(|(s, _)| *s == dialog.system)
                            .map_or("", |(_, t)| *t);
                        egui::ComboBox::from_id_salt("unit-system")
                            .selected_text(shown)
                            .show_ui(ui, |ui| {
                                for (s, t) in UNIT_SYSTEMS {
                                    ui.selectable_value(&mut dialog.system, s, t);
                                }
                            });
                        ui.end_row();
                        if dialog.system == UnitSystem::Custom {
                            ui.label("Length");
                            egui::ComboBox::from_id_salt("unit-length")
                                .selected_text(dialog.length.unit().to_string())
                                .show_ui(ui, |ui| {
                                    for l in LENGTHS {
                                        ui.selectable_value(
                                            &mut dialog.length,
                                            l,
                                            l.unit().to_string(),
                                        );
                                    }
                                });
                            ui.end_row();
                            ui.label("Mass");
                            egui::ComboBox::from_id_salt("unit-mass")
                                .selected_text(dialog.mass.unit().to_string())
                                .show_ui(ui, |ui| {
                                    for m in MASSES {
                                        ui.selectable_value(
                                            &mut dialog.mass,
                                            m,
                                            m.unit().to_string(),
                                        );
                                    }
                                });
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
        if ok {
            if let Some(d) = self.app.documents.active_mut() {
                let design = d.design_mut();
                let r = if dialog.system == UnitSystem::Custom {
                    design
                        .set_distance_display_units(dialog.length as i32)
                        .and_then(|_| design.set_mass_display_units(dialog.mass as i32))
                } else {
                    design.set_unit_system(dialog.system as i32)
                };
                if let Err(e) = r {
                    self.status = format!("Change Active Units: {e}");
                }
            }
        } else if !cancel {
            self.units_dialog = Some(dialog);
        }
    }
}
