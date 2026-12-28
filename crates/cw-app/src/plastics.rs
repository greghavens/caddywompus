//! Plastic part features in the design workspace.
use crate::{documents::DocId, shell::Shell};
use cw_design::{
    Design, EntryKey, HoleEntry,
    plastics::{BossWall, BossWebs, Landing, PilotEnd, Rim, SnapStyle},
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
struct BossDialog {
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
        let (owner, ids) = positions(selected)?;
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
const REST: &str = "FusionRestCommand";
const LIP: &str = "FusionLipCommand";
const SNAP: &str = "FusionSnapFitCommand";

pub(crate) struct PlasticDialog {
    document: DocId,
    form: Form,
}

enum Form {
    Boss(Box<BossDialog>),
    Rest([String; 6]),
    Lip {
        values: [String; 6],
        groove: bool,
        flip: bool,
    },
    Snap {
        style: SnapStyle,
        flip: bool,
        values: Vec<String>,
    },
}
struct Picks {
    sites: Vec<(EntryKey, usize)>,
    profiles: Vec<(EntryKey, usize)>,
    path: Vec<(EntryKey, usize)>,
    stock: Vec<usize>,
}
impl Picks {
    fn capture(shell: &Shell) -> Self {
        let mut stock = shell.selected_bodies();
        if stock.is_empty()
            && let Some(doc) = shell.app.documents.active()
        {
            let d = doc.design();
            let mut choices = d
                .solid_body_components()
                .into_iter()
                .enumerate()
                .filter_map(|(i, owner)| (owner == d.active_component()).then_some(i));
            if let Some(i) = choices.next()
                && choices.next().is_none()
            {
                stock.push(i);
            }
        }
        Self {
            sites: shell.selected_sketch_points(),
            profiles: shell.selected_profiles(),
            path: shell.selected_sketch_path(),
            stock,
        }
    }
    fn stock(&self) -> Result<usize, String> {
        match self.stock.as_slice() {
            [slot] => Ok(*slot),
            _ => Err("Select one target body or face".into()),
        }
    }
}
fn snap_values(style: SnapStyle) -> Vec<String> {
    let values: &[&str] = match style {
        SnapStyle::Cantilever => &[
            "0 deg", "30 mm", "10 mm", "10 mm", "5 mm", "3 mm", "6 mm", "2 mm", "2 mm", "90 deg",
            "45 deg",
        ],
        SnapStyle::Clip => &[
            "0 deg", "30 mm", "20 mm", "4 mm", "2 mm", "10 mm", "2.5 mm", "10 mm",
        ],
        SnapStyle::Catch => &["0 deg", "5 mm", "1 mm", "45 deg", "10 mm", "1 mm"],
        SnapStyle::Across => &["0 deg", "5 mm", "10 mm", "1 mm", "0 mm", "0 deg", "4 mm"],
        SnapStyle::Along => &[
            "0 deg", "30 mm", "3 mm", "6 mm", "2 mm", "1 mm", "12 mm", "1 mm", "1 mm",
        ],
    };
    values.iter().map(|s| (*s).to_owned()).collect()
}
fn selection_row(ui: &mut egui::Ui, label: &str, count: usize) {
    ui.label(label);
    ui.label(count.to_string());
    ui.end_row();
}
fn positions(selected: &[(EntryKey, usize)]) -> Result<(EntryKey, Vec<usize>), String> {
    let Some(&(owner, _)) = selected.first() else {
        return Err("Select sketch points or circle centers".into());
    };
    if selected.iter().any(|(k, _)| *k != owner) {
        return Err("Select points in one sketch".into());
    }
    Ok((owner, selected.iter().map(|&(_, id)| id).collect()))
}
fn flip_row(ui: &mut egui::Ui, flip: &mut bool) {
    ui.label("Flip direction");
    ui.checkbox(flip, "");
    ui.end_row();
}
impl Form {
    fn command(&self) -> &'static str {
        match self {
            Self::Boss(_) => BOSS,
            Self::Rest(_) => REST,
            Self::Lip { .. } => LIP,
            Self::Snap { .. } => SNAP,
        }
    }
    fn rows(&mut self, ui: &mut egui::Ui, p: &Picks) {
        if let Self::Boss(form) = self {
            return form.rows(ui, p.sites.len());
        }
        selection_row(ui, "Target body", p.stock.len());
        match self {
            Self::Boss(_) => unreachable!(),
            Self::Rest(values) => {
                selection_row(ui, "Profile", p.profiles.len());
                for (name, input) in [
                    "Height",
                    "Platform thickness",
                    "Wall thickness",
                    "Platform draft",
                    "Clearance draft",
                    "Offset",
                ]
                .into_iter()
                .zip(values)
                {
                    field(ui, name, input);
                }
            }
            Self::Lip {
                values,
                groove,
                flip,
            } => {
                selection_row(ui, "Sketch curves", p.path.len());
                ui.label("Groove");
                ui.checkbox(groove, "");
                ui.end_row();
                flip_row(ui, flip);
                for (label, input) in [
                    "Height",
                    "Width",
                    "Shoulder",
                    "Inside angle",
                    "Outside angle",
                    "Clearance",
                ]
                .into_iter()
                .zip(values)
                {
                    if label != "Clearance" || *groove {
                        field(ui, label, input);
                    }
                }
            }
            Self::Snap {
                style,
                flip,
                values,
            } => {
                selection_row(ui, "Sketch points", p.sites.len());
                flip_row(ui, flip);
                let old = *style;
                ui.label("Type");
                let name = |s| match s {
                    SnapStyle::Cantilever => "Cantilever",
                    SnapStyle::Clip => "Clip",
                    SnapStyle::Catch => "Catch",
                    SnapStyle::Across => "Perpendicular groove",
                    SnapStyle::Along => "Parallel groove",
                };
                egui::ComboBox::from_id_salt(SNAP)
                    .selected_text(name(*style))
                    .show_ui(ui, |ui| {
                        for variant in [
                            SnapStyle::Cantilever,
                            SnapStyle::Clip,
                            SnapStyle::Catch,
                            SnapStyle::Across,
                            SnapStyle::Along,
                        ] {
                            ui.selectable_value(style, variant, name(variant));
                        }
                    });
                ui.end_row();
                if old != *style {
                    *values = snap_values(*style);
                }
                for (role, input) in style.roles().iter().zip(values) {
                    let mut label = String::new();
                    for c in role.chars() {
                        if c.is_ascii_uppercase() && !label.is_empty() {
                            label.push(' ');
                        }
                        label.push(c);
                    }
                    field(ui, &label, input);
                }
            }
        }
    }
    fn apply(&mut self, d: &mut Design, p: &Picks, unit: &str) -> Result<(), String> {
        let result = match self {
            Self::Boss(dialog) => return dialog.apply(d, &p.sites, unit),
            Self::Rest(fields) => {
                let &[(owner, i)] = p.profiles.as_slice() else {
                    return Err("Select a sketch profile".into());
                };
                let [h, t, w, a, b, o] = fields;
                d.add_rest(
                    p.stock()?,
                    owner,
                    i,
                    Landing {
                        height: &measure(h, unit),
                        thickness: &measure(t, unit),
                        wall: &measure(w, unit),
                        platform_draft: &measure(a, "deg"),
                        clearance_draft: &measure(b, "deg"),
                        offset: &measure(o, unit),
                    },
                )
            }
            Self::Lip {
                values,
                groove,
                flip,
            } => {
                let chain = match p.path.as_slice() {
                    [(owner, seed)] => d
                        .sketch_path(*owner, *seed, true)
                        .map_err(|e| e.message().to_owned())?
                        .into_iter()
                        .map(|i| (*owner, i))
                        .collect(),
                    other => other.to_vec(),
                };
                let [h, w, s, a, b, c] = values;
                let gap = measure(c, unit);
                d.add_lip(
                    p.stock()?,
                    &chain,
                    Rim {
                        height: &measure(h, unit),
                        width: &measure(w, unit),
                        shoulder: &measure(s, unit),
                        inside_angle: &measure(a, "deg"),
                        outside_angle: &measure(b, "deg"),
                        clearance: groove.then_some(gap.as_str()),
                        reverse: *flip,
                    },
                )
            }
            Self::Snap {
                style,
                flip,
                values,
            } => {
                let (owner, ids) = positions(&p.sites)?;
                let dims = style
                    .roles()
                    .iter()
                    .zip(values)
                    .map(|(key, v)| {
                        measure(
                            v,
                            if key.ends_with("Angle") || key.ends_with("Rotation") {
                                "deg"
                            } else {
                                unit
                            },
                        )
                    })
                    .collect::<Vec<_>>();
                let text = dims.iter().map(String::as_str).collect::<Vec<_>>();
                d.add_snap_fit(p.stock()?, owner, &ids, *style, *flip, &text)
            }
        };
        result.map(drop).map_err(|e| e.message().to_owned())
    }
}
impl PlasticDialog {
    pub(crate) fn uses_positions(&self) -> bool {
        matches!(self.form, Form::Boss(_) | Form::Snap { .. })
    }
}
impl Shell {
    pub(crate) fn run_plastic_command(&mut self, id: &str) -> bool {
        let form = match id {
            BOSS => Form::Boss(Box::new(BossDialog {
                offset: "0 mm".into(),
                flip: false,
                sides: [Side::new(true), Side::new(false)],
                tab: 0,
            })),
            REST => {
                Form::Rest(["10 mm", "2 mm", "2 mm", "0 deg", "0 deg", "0 mm"].map(String::from))
            }
            LIP => Form::Lip {
                values: ["2 mm", "1 mm", "1 mm", "0 deg", "0 deg", "0.1 mm"].map(String::from),
                groove: false,
                flip: false,
            },
            SNAP => Form::Snap {
                style: SnapStyle::Cantilever,
                flip: false,
                values: snap_values(SnapStyle::Cantilever),
            },
            _ => return false,
        };
        if !self.in_flat_pattern()
            && let Some(document) = self.app.documents.active_id()
        {
            self.plastic_dialog = Some(PlasticDialog { document, form });
        }
        true
    }
    pub(crate) fn plastic_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.plastic_dialog.take() else {
            return;
        };
        if self.app.documents.active_id() != Some(dialog.document)
            || ctx.input(|i| i.key_pressed(egui::Key::Escape))
        {
            return;
        }
        let picks = Picks::capture(self);
        let command = dialog.form.command();
        let title = crate::labels::label(command);
        let mut cancel = false;
        let mut accept = false;
        egui::Window::new(egui::RichText::new(title.to_uppercase()).size(11.))
            .id(egui::Id::unique(command))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324., canvas.top() + 4.))
            .default_width(320.)
            .show(ctx, |ui| {
                ui.spacing_mut().text_edit_width = 150.;
                egui::Grid::new(command)
                    .num_columns(2)
                    .show(ui, |ui| dialog.form.rows(ui, &picks));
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
                match dialog.form.apply(doc.design_mut(), &picks, &unit) {
                    Ok(()) => {
                        doc.selection.clear();
                        return;
                    }
                    Err(e) => self.status = format!("{title}: {e}"),
                }
            }
        }
        self.plastic_dialog = Some(dialog);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{app::Application, selection::Selection};
    use cw_design::geometry::SketchPlane;

    #[test]
    fn commands_apply_to_selected_profile_path_and_position() {
        let mut shell = Shell::new(Application::start(None));
        let d = shell.app.documents.active_mut().unwrap().design_mut();
        let mut plane = SketchPlane::XY;
        plane.origin[2] = -1.;
        let wall = d.add_sketch_on_frame(None, plane).unwrap();
        d.add_sketch_two_point_rectangle(wall, [-5., -3.], [5., 3.])
            .unwrap();
        d.add_extrude_simple(wall, 0, "1 cm", 3).unwrap();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [-2., -2.], [2., 2.])
            .unwrap();
        let path = d
            .add_sketch_line(sketch, [-2., -2.5, 0.], [2., -2.5, 0.])
            .unwrap();
        let p = d.add_sketch_point(sketch, [1., 1., 0.]).unwrap();
        let before = d.timeline_count().unwrap();
        for id in [REST, LIP, SNAP] {
            assert!(shell.run_plastic_command(id));
            let mut cmd = shell.plastic_dialog.take().unwrap();
            assert_eq!(cmd.form.command(), id);
            let mut picks = Picks::capture(&shell);
            let d = shell.app.documents.active_mut().unwrap().design_mut();
            assert!(cmd.form.apply(d, &picks, "mm").is_err());
            picks.profiles = vec![(sketch, 0)];
            picks.path = vec![(sketch, path)];
            picks.sites = vec![(sketch, p)];
            cmd.form.apply(d, &picks, "mm").unwrap();
            assert_eq!(d.timeline_count().unwrap(), before + 1);
            assert!(d.solid_bodies()[0].volume(1e-7).unwrap() > 60.);
            d.undo().unwrap();
        }
    }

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
        let (k, id, marker) = crate::modeling::plastic_positions(d)
            .into_iter()
            .find(|(k, id, _)| *k == sketch && *id == p)
            .unwrap();
        doc.selection
            .add(Selection::new(marker.entity.unwrap(), None));
        let picks = Picks::capture(&shell);
        assert_eq!(picks.sites, [(k, id)]);
        let mut cmd = shell.plastic_dialog.take().unwrap();
        let doc = shell.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let Form::Boss(form) = &mut cmd.form else {
            unreachable!()
        };
        form.sides[0].diameter = "10".into();
        cmd.form.apply(d, &picks, "mm").unwrap();
        let vol = d.solid_bodies()[0].volume(1e-7).unwrap();
        assert!((vol - 60. - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        d.undo().unwrap();
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - 60.).abs() < 1e-6);
    }
}
