//! Native desktop commands author the same setup tree used by scripts and
//! the document archive. Only generated motion is transient.
use crate::{
    documents::{DocId, OpenDocument},
    shell::Shell,
};
use cw_cam::{
    document::{CamDocument, ObjectId},
    enums::OperationTypes,
    model::{EntityKind, EntityRef, InMemoryModel},
    params::{CamParameters, EditContext, GeometryValue},
    strategy::{CATALOGUE, Family, Strategy},
    tool::{Tool, ToolType},
};
use eframe::egui;

const SETUP: &str = "CreateSetupCmd";
const GENERATE: &str = "IronGenerateToolpath";
const TIME: &str = "IronMachiningTime";
const FOLDER: &str = "IronFolder";
const PREFIX: &str = "IronStrategy_";

fn strategy(id: &str) -> Option<Strategy> {
    let key = id.strip_prefix(PREFIX)?;
    CATALOGUE
        .iter()
        .find(|s| {
            (s.name == key || s.internal == key)
                && s.is_toolpath_strategy()
                && matches!(
                    s.family,
                    Family::Facing
                        | Family::Profile2D
                        | Family::Clearing2D
                        | Family::Hole
                        | Family::Roughing3D
                        | Family::Finishing3D
                )
        })
        .copied()
}
pub(crate) fn available(id: &str) -> bool {
    matches!(id, SETUP | GENERATE | TIME | FOLDER) || strategy(id).is_some()
}
fn field(p: &mut CamParameters, name: &str, text: &str) -> Result<(), String> {
    if text.trim().is_empty() {
        return Err(format!("enter {name}"));
    }
    p.set_expression(name, text, EditContext::default())
        .map_err(|e| e.message)
}
fn stock_body(model: &InMemoryModel, index: usize) -> Result<EntityRef, String> {
    match model.solid_instances(index) {
        [one] => Ok(one.clone()),
        [] => Err("the selected solid is no longer present".to_owned()),
        _ => Err("select an individual occurrence for machining".into()),
    }
}
fn model_selection(model: &InMemoryModel, picks: &[String]) -> Result<Vec<EntityRef>, String> {
    if picks.is_empty() {
        return Ok(model
            .entities_of_kind(EntityKind::BRepBody)
            .cloned()
            .collect());
    }
    let mut refs = Vec::new();
    for selection in picks {
        let slot = crate::select_tools::body_of(selection).ok_or("select setup solids")?;
        let body = stock_body(model, slot)?;
        if !refs.contains(&body) {
            refs.push(body);
        }
    }
    Ok(refs)
}
fn assign_geometry(
    cam: &CamDocument,
    root: ObjectId,
    model: &InMemoryModel,
    params: &mut CamParameters,
    picks: &[String],
) -> Result<(), String> {
    let setup = cam.object(root).map_err(|e| e.message)?;
    let GeometryValue::Contours(curves) = params.geometry_mut("contours").map_err(|e| e.message)?
    else {
        return Err("missing contour input".into());
    };
    let mut edges = vec![];
    let mut faces = vec![];
    for token in picks {
        let Some((kind, rest)) = token.split_once(':') else {
            return Err("select faces or a chain of edges".into());
        };
        let Some((body, index)) = rest.split_once(':') else {
            return Err("select a face or an edge".into());
        };
        let body = stock_body(model, body.parse().map_err(|_| "missing solid")?)?;
        if !setup.models.contains(&body) {
            return Err("the selected solid is outside this setup".into());
        }
        let index = index.parse().map_err(|_| "invalid boundary")?;
        let kind = match kind {
            "face" => EntityKind::BRepFace,
            "edge" => EntityKind::BRepEdge,
            _ => return Err("select a face or an edge".into()),
        };
        let entity = model
            .solid_boundary(&body, kind, index)
            .ok_or("the boundary is missing or non-planar")?;
        let target = if kind == EntityKind::BRepFace {
            &mut faces
        } else {
            &mut edges
        };
        if !target.contains(&entity) {
            target.push(entity);
        }
    }
    if !edges.is_empty() {
        curves
            .create_new_chain_selection()
            .set_input_geometry(edges)
            .map_err(|e| e.message)?;
    }
    for face in faces {
        curves
            .create_new_face_contour_selection()
            .set_input_geometry(vec![face])
            .map_err(|e| e.message)?;
    }
    Ok(())
}
#[derive(Clone)]
struct Cutter {
    number: i32,
    diameter: f64,
    spindle: f64,
    feed: f64,
    plunge: f64,
    pitch: f64,
    step: f64,
    depth: f64,
    allowance: f64,
}
impl Default for Cutter {
    fn default() -> Self {
        Self {
            number: 1,
            diameter: 6.,
            spindle: 5000.,
            feed: 1000.,
            plunge: 333.,
            pitch: 2.,
            step: 2.,
            depth: 0.,
            allowance: 0.,
        }
    }
}
impl Cutter {
    fn tool(&self, strategy: Strategy) -> Result<Tool, String> {
        if self.number <= 0
            || [
                self.diameter,
                self.spindle,
                self.feed,
                self.plunge,
                self.pitch,
                self.step,
            ]
            .iter()
            .any(|v| !v.is_finite() || *v <= 0.)
            || !self.depth.is_finite()
            || !self.allowance.is_finite()
        {
            return Err("enter positive finite cutter, step, spindle and feed values".into());
        }
        let kind = match strategy.name {
            "drill" => ToolType::Drill,
            "thread" => ToolType::ThreadMill,
            "face" => ToolType::FaceMill,
            "chamfer" | "chamfer2d" => ToolType::ChamferMill,
            _ => ToolType::FlatEndMill,
        };
        let mut tool = Tool::new(
            &format!("T{}-{}-{}", self.number, kind.value(), self.diameter),
            kind,
        );
        tool.number = self.number;
        tool.length_offset = self.number;
        tool.diameter_offset = self.number;
        tool.geometry.cutter_diameter = self.diameter * 0.1;
        let preset = tool.preset_mut(0).map_err(|e| e.message)?;
        preset.spindle_speed = self.spindle;
        preset.cutting_feed = self.feed;
        preset.plunge_feed = self.plunge;
        Ok(tool)
    }
}

enum Request {
    Setup { stock: [f64; 3] },
    Folder,
    Cut { strategy: Strategy, cutter: Cutter },
    Generate,
    Time,
}
pub(crate) struct Dialog {
    doc: DocId,
    revision: u64,
    title: String,
    name: String,
    target: Option<ObjectId>,
    request: Request,
}
fn container(cam: &CamDocument) -> Option<ObjectId> {
    cam.active().or_else(|| cam.setups().last().copied())
}
impl Dialog {
    fn start(doc: &mut OpenDocument, id: &str) -> Result<Self, String> {
        let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_string())?;
        let request = match id {
            SETUP => Request::Setup {
                stock: [1., 1., 0.],
            },
            FOLDER => Request::Folder,
            GENERATE => Request::Generate,
            TIME => Request::Time,
            _ => Request::Cut {
                strategy: strategy(id).ok_or("unknown machining strategy")?,
                cutter: Cutter::default(),
            },
        };
        let target = container(cam);
        if !matches!(request, Request::Setup { .. }) && target.is_none() {
            return Err("create a milling setup first".into());
        }
        Ok(Self {
            target,
            request,
            doc: doc.id(),
            revision: doc.design().state_revision(),
            name: String::new(),
            title: crate::shell::display_label(id),
        })
    }
    fn run(&self, doc: &mut OpenDocument) -> Result<String, String> {
        if self.doc != doc.id() || self.revision != doc.design().state_revision() {
            return Err("the design changed during setup".into());
        }
        let picks: Vec<_> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let (cam, model) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
        let result = match &self.request {
            Request::Setup { stock } => {
                if stock.iter().any(|x| !x.is_finite() || *x < 0.) {
                    return Err("invalid stock allowance".into());
                }
                let mut setup = cam.create_setup_input(OperationTypes::MillingOperation);
                setup.models = model_selection(model, &picks)?;
                if setup.models.is_empty() {
                    return Err("select a model body".into());
                }
                setup.name = self.name.trim().to_owned();
                for (role, length) in [
                    "job_stockOffsetSides",
                    "job_stockOffsetTop",
                    "job_stockOffsetBottom",
                ]
                .into_iter()
                .zip(stock)
                {
                    field(&mut setup.parameters, role, &format!("{length} mm"))?;
                }
                let id = cam.add_setup(setup).map_err(|e| e.message)?;
                cam.activate(id).map_err(|e| e.message)?;
                cam.object(id).map_err(|e| e.message)?.name.clone()
            }
            Request::Folder => {
                let id = cam
                    .add_folder(self.target.ok_or("select a setup")?, self.name.trim())
                    .map_err(|e| e.message)?;
                cam.activate(id).map_err(|e| e.message)?;
                cam.object(id).map_err(|e| e.message)?.name.clone()
            }
            Request::Cut { strategy, cutter } => {
                let parent = self.target.ok_or("select a setup")?;
                let setup = cam
                    .parent_setup(parent)
                    .map_err(|e| e.message)?
                    .unwrap_or(parent);
                let mut operation = cam
                    .create_operation_input(strategy.name)
                    .map_err(|e| e.message)?;
                operation.display_name = self.name.trim().to_owned();
                operation.set_tool(cutter.tool(*strategy)?);
                for (key, n) in [
                    ("stepover", cutter.pitch),
                    ("maximumStepdown", cutter.step),
                    ("bottomHeight_offset", cutter.depth),
                    ("stockToLeave", cutter.allowance),
                ] {
                    field(&mut operation.parameters, key, &format!("{n} mm"))?;
                }
                assign_geometry(cam, setup, model, &mut operation.parameters, &picks)?;
                let id = cam
                    .add_operation(parent, operation, model)
                    .map_err(|e| e.message)?;
                cam.object(id).map_err(|e| e.message)?.name.clone()
            }
            Request::Generate | Request::Time => {
                let parent = self.target.ok_or("select a setup")?;
                let ids = cam.all_operations(Some(parent));
                if ids.is_empty() {
                    return Err("select a setup containing operations".into());
                }
                if matches!(self.request, Request::Generate) {
                    let job = cam
                        .generate_toolpath(&[parent], model)
                        .map_err(|e| e.message)?;
                    for &id in &job.operations {
                        let op = cam.object(id).map_err(|e| e.message)?;
                        if !op.error.is_empty() {
                            return Err(format!("{} · {}", op.name, op.error));
                        }
                    }
                    format!("{} operations", job.operations.len())
                } else {
                    for id in ids {
                        if !cam.is_effectively_suppressed(id) && !cam.is_toolpath_valid(id) {
                            let op = cam.object(id).map_err(|e| e.message)?;
                            return Err(format!("generate {}", op.name));
                        }
                    }
                    let report = cam
                        .machining_time(&[parent], 1., 30000., 15.)
                        .map_err(|e| e.message)?;
                    format!(
                        "{:.2} min · {:.2} mm feed · {:.2} mm rapid · {} tool changes",
                        report.machining_time / 60.,
                        report.feed_distance * 10.,
                        report.rapid_distance * 10.,
                        report.tool_change_count
                    )
                }
            }
        };
        Ok(format!("{} · {result}", self.title))
    }
}

fn length(ui: &mut egui::Ui, label: &str, x: &mut f64, units: &str) {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.add(
            egui::DragValue::new(x)
                .speed(0.1)
                .suffix(format!(" {units}")),
        );
    });
}
impl Dialog {
    fn show(&mut self, ui: &mut egui::Ui, cam: &CamDocument) {
        if !matches!(self.request, Request::Setup { .. }) {
            let name = self
                .target
                .and_then(|k| cam.object(k).ok())
                .map_or("", |o| o.name.as_str());
            egui::ComboBox::from_label("Setup")
                .selected_text(name)
                .show_ui(ui, |ui| {
                    for id in cam.setups() {
                        if let Ok(entry) = cam.object(id) {
                            ui.selectable_value(&mut self.target, Some(id), &entry.name);
                            for k in cam.all_operations(Some(id)) {
                                if let Ok(Some(parent)) = cam.parent(k)
                                    && parent != id
                                    && let Ok(folder) = cam.object(parent)
                                    && matches!(folder.kind, cw_cam::document::ObjectKind::Folder)
                                    && cam
                                        .children(parent)
                                        .is_ok_and(|list| list.first() == Some(&k))
                                {
                                    ui.selectable_value(
                                        &mut self.target,
                                        Some(parent),
                                        format!("  {}", folder.name),
                                    );
                                }
                            }
                        }
                    }
                });
        }
        if !matches!(self.request, Request::Generate | Request::Time) {
            ui.horizontal(|ui| {
                ui.label("Name");
                ui.text_edit_singleline(&mut self.name);
            });
        }
        match &mut self.request {
            Request::Setup { stock } => {
                for (name, v) in ["Side offset", "Top offset", "Bottom offset"]
                    .into_iter()
                    .zip(stock)
                {
                    length(ui, name, v, "mm");
                }
            }
            Request::Cut { cutter, .. } => {
                ui.horizontal(|ui| {
                    ui.label("Tool number");
                    ui.add(egui::DragValue::new(&mut cutter.number).range(1..=9999));
                });
                for (label, n, unit) in [
                    ("Diameter", &mut cutter.diameter, "mm"),
                    ("Spindle speed", &mut cutter.spindle, "rpm"),
                    ("Cutting feed", &mut cutter.feed, "mm/min"),
                    ("Plunge feed", &mut cutter.plunge, "mm/min"),
                    ("Stepover", &mut cutter.pitch, "mm"),
                    ("Maximum stepdown", &mut cutter.step, "mm"),
                    ("Bottom offset", &mut cutter.depth, "mm"),
                    ("Stock to leave", &mut cutter.allowance, "mm"),
                ] {
                    length(ui, label, n, unit);
                }
            }
            Request::Generate | Request::Time => {
                if let Some(root) = self.target {
                    for id in cam.all_operations(Some(root)) {
                        if let Ok(op) = cam.object(id) {
                            ui.horizontal(|ui| {
                                ui.label(&op.name);
                                if cam.is_effectively_suppressed(id) {
                                    ui.label("Suppressed");
                                } else if !op.error.is_empty() {
                                    ui.label(&op.error);
                                } else if let Some(path) =
                                    cam.toolpath(id).filter(|_| cam.is_toolpath_valid(id))
                                {
                                    ui.label(format!("{} moves", path.moves.len()));
                                } else {
                                    ui.label("Requires generation");
                                }
                            });
                        }
                    }
                }
            }
        }
    }
}
impl Shell {
    pub(crate) fn run_manufacturing(&mut self, id: &str) -> bool {
        if !available(id) {
            return false;
        }
        let Some(doc) = self.app.documents.active_mut() else {
            return true;
        };
        match Dialog::start(doc, id) {
            Ok(input) => self.machining_input = Some(input),
            Err(reason) => self.status = reason,
        }
        true
    }

    pub(crate) fn machining_window(&mut self, ctx: &egui::Context) {
        let Some(mut input) = self.machining_input.take() else {
            return;
        };
        let Some(doc) = self
            .app
            .documents
            .active_mut()
            .filter(|d| d.id() == input.doc)
        else {
            return;
        };
        let (mut apply, mut cancel, mut open) = (false, false, true);
        let Ok((cam, _)) = doc.manufacturing() else {
            return;
        };
        egui::Window::new(input.title.clone())
            .open(&mut open)
            .collapsible(false)
            .show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .max_height(440.)
                    .show(ui, |ui| input.show(ui, cam));
                ui.horizontal(|ui| {
                    apply = ui.button("OK").clicked();
                    cancel = ui.button("Cancel").clicked();
                });
            });
        if apply {
            match input.run(doc) {
                Ok(status) => {
                    doc.selection.clear();
                    self.status = status;
                    return;
                }
                Err(reason) => self.status = reason,
            }
        }
        if open && !cancel {
            self.machining_input = Some(input);
        }
    }
}
