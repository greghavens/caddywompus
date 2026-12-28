//! Sheet features on the active design and a read-only developed view.
use crate::{bodies::BodyMeshes, documents::DocId, shell::Shell};
use cw_design::{Design, EntryKey, sheet_metal::SheetSide};
use eframe::egui;
use std::rc::Rc;

const FLANGE: &str = "FusionSheetMetalFlangeCommand";
const FLAT: &str = "FusionSheetMetalFlatPatternCmd";
pub(crate) const FINISH: &str = "FusionSheetMetalExitFlatPatternCmd";

pub(crate) struct Flange {
    document: DocId,
    gauge: String,
    radius: String,
    side: SheetSide,
    height: String,
    angle: String,
    flip: bool,
}
pub(crate) struct FlatView {
    doc: DocId,
    revision: u64,
    meshes: Rc<BodyMeshes>,
}
#[derive(Default)]
struct Picks {
    profiles: Vec<(EntryKey, usize)>,
    edges: Vec<(usize, usize)>,
    faces: Vec<(usize, usize)>,
    solids: Vec<usize>,
}
impl Picks {
    fn capture(shell: &Shell) -> Self {
        let mut picks = Self {
            profiles: shell.selected_profiles(),
            solids: shell.selected_bodies(),
            ..Self::default()
        };
        if let Some(doc) = shell.app.documents.active() {
            for selection in doc.selection.iter() {
                let Some((kind, rest)) = selection.entity.id().split_once(':') else {
                    continue;
                };
                let Some((body, slot)) = rest.split_once(':') else {
                    continue;
                };
                let (Ok(body), Ok(slot)) = (body.parse(), slot.parse()) else {
                    continue;
                };
                match kind {
                    "edge" => picks.edges.push((body, slot)),
                    "face" => picks.faces.push((body, slot)),
                    _ => {}
                }
            }
        }
        picks
    }
    fn apply(&self, d: &mut Design, fields: &Flange, unit: &str) -> Result<(), String> {
        let distance = |text: &str| {
            let text = text.trim();
            if text.parse::<f64>().is_ok() {
                format!("{text} {unit}")
            } else {
                text.to_owned()
            }
        };
        let result = match (self.profiles.as_slice(), self.edges.as_slice()) {
            ([(sketch, i)], []) => d.add_base_flange(
                *sketch,
                *i,
                &distance(&fields.gauge),
                &distance(&fields.radius),
                fields.side,
            ),
            ([], [(b, _), ..]) if self.edges.iter().all(|(body, _)| body == b) => {
                let source = d
                    .sheet_metal_source(*b)
                    .map_err(|e| e.message().to_owned())?;
                let slots: Vec<_> = self.edges.iter().map(|e| e.1).collect();
                let angle = fields.angle.trim();
                let angle = if angle.parse::<f64>().is_ok() {
                    format!("{angle} deg")
                } else {
                    angle.to_owned()
                };
                d.add_edge_flange(
                    source,
                    &slots,
                    &distance(&fields.height),
                    &angle,
                    fields.flip,
                )
            }
            _ => return Err("Select one profile or straight edges of one sheet".into()),
        };
        result.map(|_| ()).map_err(|e| e.message().to_owned())
    }

    fn unfold(&self, d: &Design) -> Result<Rc<BodyMeshes>, String> {
        let body = match self.solids.as_slice() {
            [i] => *i,
            [] => {
                let mut candidates = d
                    .solid_body_keys()
                    .into_keys()
                    .filter(|&i| d.sheet_metal_source(i).is_ok());
                let Some(i) = candidates.next() else {
                    return Err("Select a sheet metal body".into());
                };
                if candidates.next().is_some() {
                    return Err("Select one sheet metal body".into());
                }
                i
            }
            _ => return Err("Select one sheet metal body".into()),
        };
        if self.faces.len() > 1 {
            return Err("Select one stationary face".into());
        }
        let source = d
            .sheet_metal_source(body)
            .map_err(|e| e.message().to_owned())?;
        let face = self.faces.first().map(|f| f.1);
        let pattern = d
            .flange_flat_pattern(source, face)
            .map_err(|e| e.message().to_owned())?;
        let mut meshes = BodyMeshes::build(std::slice::from_ref(pattern.flat_body()));
        if let Some(lines) = pattern.bend_lines_body() {
            let line_mesh = BodyMeshes::build(std::slice::from_ref(&lines));
            meshes.edges.extend(line_mesh.edges);
            let first = pattern.flat_body().edges().len();
            meshes
                .edge_ids
                .extend(line_mesh.edge_ids.into_iter().map(|id| first + id));
        }
        for f in &mut meshes.faces {
            f.body = body;
        }
        meshes.edge_bodies.resize(meshes.edges.len(), body);
        meshes.edge_bodies.fill(body);
        meshes.vertex_bodies.fill(body);
        Ok(Rc::new(meshes))
    }
}

impl Shell {
    pub(crate) fn in_flat_pattern(&self) -> bool {
        self.flat_view.as_ref().is_some_and(|v| {
            self.app
                .documents
                .active()
                .is_some_and(|doc| doc.id() == v.doc && doc.design().state_revision() == v.revision)
        })
    }
    pub(crate) fn flat_meshes(&self) -> Option<Rc<BodyMeshes>> {
        self.flat_view
            .as_ref()
            .filter(|_| self.in_flat_pattern())
            .map(|v| Rc::clone(&v.meshes))
    }
    pub(crate) fn run_sheet_command(&mut self, id: &str) -> bool {
        if !matches!(id, FLANGE | FLAT | FINISH) {
            return false;
        }
        let Some(doc) = self.app.documents.active() else {
            return true;
        };
        match id {
            FLANGE => {
                if self.in_flat_pattern() {
                    return true;
                }
                self.sheet_dialog = Some(Flange {
                    document: doc.id(),
                    gauge: "1 mm".into(),
                    radius: "1 mm".into(),
                    side: SheetSide::Positive,
                    height: "20 mm".into(),
                    angle: "90 deg".into(),
                    flip: false,
                });
            }
            FLAT => {
                let picks = Picks::capture(self);
                let revision = doc.design().state_revision();
                match picks.unfold(doc.design()) {
                    Ok(meshes) => {
                        self.flat_view = Some(FlatView {
                            doc: doc.id(),
                            revision,
                            meshes,
                        });
                        self.sheet_dialog = None;
                        if let Some(doc) = self.app.documents.active_mut() {
                            doc.selection.clear();
                        }
                        self.fit();
                    }
                    Err(e) => self.status = e,
                }
            }
            FINISH => {
                if self.flat_view.take().is_some() {
                    if let Some(doc) = self.app.documents.active_mut() {
                        doc.selection.clear();
                    }
                    self.fit();
                }
            }
            _ => return false,
        }
        true
    }
    pub(crate) fn sheet_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut fields) = self.sheet_dialog.take() else {
            return;
        };
        if self.app.documents.active_id() != Some(fields.document)
            || ctx.input(|i| i.key_pressed(egui::Key::Escape))
        {
            return;
        }
        let picks = Picks::capture(self);
        let unit = crate::grid_dialogs::active_unit(self).unit().to_string();
        let mut accept = false;
        let mut cancel = false;
        let title = crate::labels::label(FLANGE);
        egui::Window::new(egui::RichText::new(title.to_uppercase()).size(11.))
            .id(egui::Id::new(FLANGE))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324., canvas.top() + 4.))
            .default_width(320.)
            .show(ctx, |ui| {
                egui::Grid::new(FLANGE)
                    .num_columns(2)
                    .spacing([12., 6.])
                    .show(ui, |ui| {
                        ui.label("Profile or edges");
                        ui.label((picks.profiles.len() + picks.edges.len()).to_string());
                        ui.end_row();
                        if picks.edges.is_empty() {
                            ui.label("Thickness");
                            ui.text_edit_singleline(&mut fields.gauge);
                            ui.end_row();
                            ui.label("Bend Radius");
                            ui.text_edit_singleline(&mut fields.radius);
                            ui.end_row();
                            ui.label("Orientation");
                            ui.horizontal(|ui| {
                                ui.selectable_value(
                                    &mut fields.side,
                                    SheetSide::Positive,
                                    "Side 1",
                                );
                                ui.selectable_value(
                                    &mut fields.side,
                                    SheetSide::Negative,
                                    "Side 2",
                                );
                                ui.selectable_value(
                                    &mut fields.side,
                                    SheetSide::Centered,
                                    "Centered",
                                );
                            });
                            ui.end_row();
                        } else {
                            ui.label("Height");
                            ui.text_edit_singleline(&mut fields.height);
                            ui.end_row();
                            ui.label("Angle");
                            ui.text_edit_singleline(&mut fields.angle);
                            ui.end_row();
                            ui.label("Flip");
                            ui.checkbox(&mut fields.flip, "");
                            ui.end_row();
                        }
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel = ui.button("Cancel").clicked();
                    accept = ui.button("OK").clicked();
                });
            });
        if cancel {
            return;
        }
        if accept && let Some(doc) = self.app.documents.active_mut() {
            match picks.apply(doc.design_mut(), &fields, &unit) {
                Ok(()) => {
                    doc.selection.clear();
                    return;
                }
                Err(msg) => self.status = format!("{title}: {msg}"),
            }
        }
        self.sheet_dialog = Some(fields);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        app::Application,
        selection::{EntityRef, Selection},
    };
    use cw_design::geometry::SketchPlane;
    #[test]
    fn sketch_to_fold_and_flat_pattern_uses_native_command_selections() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])
            .unwrap();
        let p = crate::modeling::sketch_scene(doc.design())
            .into_iter()
            .find(|p| matches!(p.source, crate::viewport::Source::Profile(_, 0)))
            .unwrap();
        doc.selection.add(Selection::new(p.entity.unwrap(), None));
        assert!(ui.run_sheet_command(FLANGE));
        let mut f = ui.sheet_dialog.take().unwrap();
        f.gauge = "2.5".into();
        f.radius = "2.5".into();
        let picks = Picks::capture(&ui);
        let doc = ui.app.documents.active_mut().unwrap();
        picks.apply(doc.design_mut(), &f, "mm").unwrap();
        let plate = ui.body_meshes();
        let edge = plate
            .edges
            .iter()
            .position(|e| {
                e.iter()
                    .all(|p| (p.y - 6.).abs() < 1e-6 && p.z.abs() < 1e-6)
            })
            .unwrap();
        let doc = ui.app.documents.active_mut().unwrap();
        doc.selection.clear();
        doc.selection.add(Selection::new(
            EntityRef::new("Edges", format!("edge:0:{}", plate.edge_ids[edge])),
            None,
        ));
        assert!(ui.run_sheet_command(FLANGE));
        let fields = ui.sheet_dialog.take().unwrap();
        let picks = Picks::capture(&ui);
        let doc = ui.app.documents.active_mut().unwrap();
        picks.apply(doc.design_mut(), &fields, "mm").unwrap();
        doc.selection.clear();
        let before = doc.design().state_revision();
        let folded = ui.body_meshes();
        assert!(folded.vertices.iter().any(|p| p.z < -1.));
        assert!(ui.run_sheet_command(FLAT));
        assert!(ui.in_flat_pattern(), "{}", ui.status);
        let flat = ui.body_meshes();
        assert!(flat.vertices.iter().all(|v| v.z >= -0.26 && v.z < 1e-7));
        assert!(flat.vertices.iter().any(|v| v.y > 7.));
        assert!(flat.edges.len() >= 14);
        assert!(
            ui.app
                .layout
                .all_tabs()
                .iter()
                .any(|t| t.asset == "FlatPatternAssetType" && t.contextual_finish_id == FINISH)
        );
        assert!(ui.run_sheet_command(FINISH));
        assert_eq!(folded.vertices, ui.body_meshes().vertices);
        assert_eq!(
            ui.app.documents.active().unwrap().design().state_revision(),
            before
        );
        assert!(ui.run_sheet_command(FLAT));
        ui.app
            .documents
            .active_mut()
            .unwrap()
            .design_mut()
            .undo()
            .unwrap();
        assert!(!ui.in_flat_pattern());
        assert_eq!(ui.body_meshes().faces.len(), 6);
    }
}
