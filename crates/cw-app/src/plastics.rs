//! Plastic part features in the design workspace.
use crate::{documents::DocId, shell::Shell};
use cw_design::{
    Design, EntryKey, HoleEntry,
    plastics::{BossWall, BossWebs, PilotEnd},
};
use eframe::egui;

const BOSS: &str = "FusionBossCommand";
#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Seat {
    #[default]
    Plain,
    Flat,
    Cone,
}
#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Stop {
    #[default]
    Through,
    Depth,
    Wall,
}

struct Side {
    enabled: bool,
    diameter: String,
    clearance: String,
    drill: bool,
    bore: String,
    stop: Stop,
    depth: String,
    seat: Seat,
    major: String,
    shoulder: String,
    angle: String,
    reinforce: bool,
    count: String,
    length: String,
    width: String,
    recess: String,
    turn: String,
    sweep: String,
}

fn field(ui: &mut egui::Ui, label: &str, text: &mut String) {
    ui.label(label);
    ui.text_edit_singleline(text);
    ui.end_row();
}
fn measure(s: &str, unit: &str) -> String {
    if s.trim().parse::<f64>().is_ok() {
        format!("{} {unit}", s.trim())
    } else {
        s.to_owned()
    }
}
impl Side {
    fn new(enabled: bool) -> Self {
        Self {
            enabled,
            diameter: "8 mm".into(),
            clearance: "0 mm".into(),
            drill: false,
            bore: "3 mm".into(),
            stop: Stop::Through,
            depth: "2 mm".into(),
            seat: Seat::Plain,
            major: "6 mm".into(),
            shoulder: "1 mm".into(),
            angle: "90 deg".into(),
            reinforce: false,
            count: "4".into(),
            length: "7 mm".into(),
            width: "1 mm".into(),
            recess: "0 mm".into(),
            turn: "0 deg".into(),
            sweep: "360 deg".into(),
        }
    }
    fn form(&mut self, ui: &mut egui::Ui, receiver: bool) {
        field(ui, "Diameter", &mut self.diameter);
        field(ui, "Clearance", &mut self.clearance);
        ui.label("Hole");
        ui.checkbox(&mut self.drill, "");
        ui.end_row();
        if self.drill {
            field(ui, "Hole diameter", &mut self.bore);
            if receiver {
                ui.label("Extent");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.stop, Stop::Through, "Through");
                    ui.selectable_value(&mut self.stop, Stop::Depth, "Depth");
                    ui.selectable_value(&mut self.stop, Stop::Wall, "Wall");
                });
                ui.end_row();
                if self.stop != Stop::Through {
                    field(
                        ui,
                        if self.stop == Stop::Depth {
                            "Depth"
                        } else {
                            "Wall thickness"
                        },
                        &mut self.depth,
                    );
                }
            }
            ui.label("Seat");
            ui.horizontal(|ui| {
                ui.selectable_value(&mut self.seat, Seat::Plain, "None");
                ui.selectable_value(&mut self.seat, Seat::Flat, "Counterbore");
                ui.selectable_value(&mut self.seat, Seat::Cone, "Countersink");
            });
            ui.end_row();
            if self.seat != Seat::Plain {
                field(ui, "Seat diameter", &mut self.major);
                if self.seat == Seat::Flat {
                    field(ui, "Seat depth", &mut self.shoulder);
                } else {
                    field(ui, "Angle", &mut self.angle);
                }
            }
        }
        ui.label("Ribs");
        ui.checkbox(&mut self.reinforce, "");
        ui.end_row();
        if self.reinforce {
            for (label, s) in [
                ("Count", &mut self.count),
                ("Length", &mut self.length),
                ("Thickness", &mut self.width),
                ("Recess", &mut self.recess),
                ("Rotation", &mut self.turn),
                ("Sweep", &mut self.sweep),
            ] {
                field(ui, label, s);
            }
        }
    }
    fn wall(&mut self, unit: &str) -> Option<BossWall<'_>> {
        if !self.enabled {
            return None;
        }
        for v in [
            &mut self.diameter,
            &mut self.clearance,
            &mut self.bore,
            &mut self.depth,
            &mut self.major,
            &mut self.shoulder,
            &mut self.length,
            &mut self.width,
            &mut self.recess,
        ] {
            *v = measure(v, unit);
        }
        for v in [&mut self.angle, &mut self.turn, &mut self.sweep] {
            *v = measure(v, "deg");
        }
        let (end, seat) = if self.drill {
            let end = match self.stop {
                Stop::Through => PilotEnd::Through,
                Stop::Wall => PilotEnd::Wall(&self.depth),
                Stop::Depth => PilotEnd::Depth(&self.depth),
            };
            let seat = match self.seat {
                Seat::Plain => HoleEntry::Simple,
                Seat::Flat => HoleEntry::Counterbore {
                    diameter: &self.major,
                    depth: &self.shoulder,
                },
                Seat::Cone => HoleEntry::Countersink {
                    diameter: &self.major,
                    angle: &self.angle,
                },
            };
            (end, seat)
        } else {
            (PilotEnd::Through, HoleEntry::Simple)
        };
        Some(BossWall {
            diameter: &self.diameter,
            clearance: &self.clearance,
            hole: self.drill.then_some(self.bore.as_str()),
            end,
            seat,
            ribs: self.reinforce.then_some(BossWebs {
                count: &self.count,
                length: &self.length,
                thickness: &self.width,
                offset: &self.recess,
                rotation: &self.turn,
                sweep: &self.sweep,
            }),
        })
    }
}
pub(crate) struct BossDialog {
    document: DocId,
    offset: String,
    flip: bool,
    sides: [Side; 2],
    tab: usize,
}
impl BossDialog {
    fn apply(
        &mut self,
        d: &mut Design,
        selected: &[(EntryKey, usize)],
        unit: &str,
    ) -> Result<(), String> {
        let Some(&(owner, _)) = selected.first() else {
            return Err("Select sketch points or circle centers".into());
        };
        if selected.iter().any(|(k, _)| *k != owner) {
            return Err("Select positions in one sketch".into());
        }
        let ids = selected.iter().map(|&(_, id)| id).collect::<Vec<_>>();
        let [first, second] = &mut self.sides;
        d.add_boss(
            owner,
            &ids,
            &measure(&self.offset, unit),
            self.flip,
            [first.wall(unit), second.wall(unit)],
        )
        .map(drop)
        .map_err(|e| e.message().to_owned())
    }
    fn rows(&mut self, ui: &mut egui::Ui, count: usize) {
        ui.label("Sketch points");
        ui.label(count.to_string());
        ui.end_row();
        field(ui, "Offset", &mut self.offset);
        ui.label("Flip direction");
        ui.checkbox(&mut self.flip, "");
        ui.end_row();
        ui.label("Sides");
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.tab, 0, "Head");
            ui.selectable_value(&mut self.tab, 1, "Receiver");
        });
        ui.end_row();
        let side = &mut self.sides[self.tab];
        ui.label("Create");
        ui.checkbox(&mut side.enabled, "");
        ui.end_row();
        if side.enabled {
            side.form(ui, self.tab == 1);
        }
    }
}
impl Shell {
    pub(crate) fn run_plastic_command(&mut self, id: &str) -> bool {
        if id != BOSS {
            return false;
        }
        if !self.in_flat_pattern()
            && let Some(document) = self.app.documents.active_id()
        {
            self.boss_dialog = Some(BossDialog {
                document,
                offset: "0 mm".into(),
                flip: false,
                sides: [Side::new(true), Side::new(false)],
                tab: 0,
            });
        }
        true
    }
    pub(crate) fn plastic_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.boss_dialog.take() else {
            return;
        };
        if self.app.documents.active_id() != Some(dialog.document)
            || ctx.input(|i| i.key_pressed(egui::Key::Escape))
        {
            return;
        }
        let picks = self.selected_sketch_points();
        let title = crate::labels::label(BOSS);
        let mut cancel = false;
        let mut accept = false;
        egui::Window::new(egui::RichText::new(title.to_uppercase()).size(11.))
            .id(egui::Id::unique(BOSS))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324., canvas.top() + 4.))
            .default_width(320.)
            .show(ctx, |ui| {
                ui.spacing_mut().text_edit_width = 150.;
                egui::Grid::new(BOSS)
                    .num_columns(2)
                    .show(ui, |ui| dialog.rows(ui, picks.len()));
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel = ui.button("Cancel").clicked();
                    accept = ui.button("OK").clicked();
                });
            });
        if cancel {
            return;
        }
        if accept {
            let unit = crate::grid_dialogs::active_unit(self).unit().to_string();
            if let Some(doc) = self.app.documents.active_mut() {
                match dialog.apply(doc.design_mut(), &picks, &unit) {
                    Ok(()) => {
                        doc.selection.clear();
                        return;
                    }
                    Err(e) => self.status = format!("{title}: {e}"),
                }
            }
        }
        self.boss_dialog = Some(dialog);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{app::Application, selection::Selection};
    use cw_design::geometry::SketchPlane;

    #[test]
    fn command_consumes_selected_sketch_points_with_active_lengths() {
        let mut shell = Shell::new(Application::start(None));
        assert!(shell.run_plastic_command(BOSS));
        let doc = shell.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let mut plane = SketchPlane::XY;
        plane.origin[2] = 2.;
        let plate = d.add_sketch_on_frame(None, plane).unwrap();
        d.add_sketch_two_point_rectangle(plate, [-5., -3.], [5., 3.])
            .unwrap();
        d.add_extrude_simple(plate, 0, "1 cm", 3).unwrap();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let p = d.add_sketch_point(sketch, [1., 1., 0.]).unwrap();
        let (k, id, marker) = crate::modeling::boss_locations(d)
            .into_iter()
            .find(|(k, id, _)| *k == sketch && *id == p)
            .unwrap();
        doc.selection
            .add(Selection::new(marker.entity.unwrap(), None));
        let picks = shell.selected_sketch_points();
        assert_eq!(picks, [(k, id)]);
        let mut cmd = shell.boss_dialog.take().unwrap();
        let doc = shell.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        cmd.sides[0].diameter = "10".into();
        cmd.apply(d, &picks, "mm").unwrap();
        let vol = d.solid_bodies()[0].volume(1e-7).unwrap();
        assert!((vol - 60. - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        d.undo().unwrap();
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - 60.).abs() < 1e-6);
    }
}
