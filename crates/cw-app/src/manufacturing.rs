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
mod additive;
pub(crate) mod browser;
mod library;
mod nesting;
mod output;
mod preview;
pub(crate) mod sheet_models;

/// The Manufacture workspace.
pub(crate) const WORKSPACE: &str = "CAMEnvironment";

const PROGRAM: &str = "IronNcProgram";
const POST: &str = "IronPostProcess";
const SHEET: &str = "IronSetupSheetSwitchboard";
pub(crate) use preview::Preview;
const SIMULATE: &str = "IronSimulation";

const SETUP: &str = "CreateSetupCmd";
const GENERATE: &str = "IronGenerateToolpath";
const TIME: &str = "IronMachiningTime";
const FOLDER: &str = "IronFolder";
const PREFIX: &str = "IronStrategy_";

/// The Manufacture workspace's browser tree of a document.
pub(crate) fn browser_tree(
    doc: &mut OpenDocument,
    name: &str,
    units: &str,
    named_views: &[String],
) -> Result<crate::browser::Node, String> {
    let OpenDocument {
        doc: file,
        manufacturing,
        ..
    } = doc;
    let (cam, model) = manufacturing
        .resolve(file)
        .map_err(|e| e.message().to_owned())?;
    Ok(browser::build(
        file.design(),
        cam,
        model,
        name,
        units,
        named_views,
    ))
}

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
    matches!(
        id,
        SETUP | GENERATE | TIME | FOLDER | SIMULATE | PROGRAM | POST | SHEET
    ) || strategy(id).is_some()
        || additive::Action::start(id).is_some()
        || matches!(
            id,
            nesting::CREATE
                | nesting::GENERATE
                | nesting::EXPORT
                | library::LIBRARY
                | sheet_models::CREATE
        )
}
fn field(p: &mut CamParameters, name: &str, text: &str) -> Result<(), String> {
    if text.trim().is_empty() {
        return Err(format!("enter {name}"));
    }
    p.set_expression(name, text, EditContext::default())
        .map_err(|e| e.message)
}
/// The body behind a viewport slot: of the nest sheet's model `shown`, or of the design.
fn stock_body(
    model: &InMemoryModel,
    shown: Option<&str>,
    index: usize,
) -> Result<EntityRef, String> {
    if let Some(id) = shown {
        return model
            .sheet_model_bodies(id)
            .get(index)
            .cloned()
            .ok_or_else(|| "the selected solid is no longer present".to_owned());
    }
    match model.solid_instances(index) {
        [one] => Ok(one.clone()),
        [] => Err("the selected solid is no longer present".to_owned()),
        _ => Err("select an individual occurrence for machining".into()),
    }
}
fn model_selection(
    model: &InMemoryModel,
    shown: Option<&str>,
    picks: &[String],
) -> Result<Vec<EntityRef>, String> {
    if let Some(id) = shown
        && !picks
            .iter()
            .any(|p| crate::select_tools::body_of(p).is_some())
    {
        return Ok(sheet_models::parts(model, id));
    }
    if picks.is_empty() {
        return Ok(model
            .entities_of_kind(EntityKind::BRepBody)
            .cloned()
            .collect());
    }
    let mut refs = Vec::new();
    for selection in picks {
        let slot = crate::select_tools::body_of(selection).ok_or("select setup solids")?;
        let body = stock_body(model, shown, slot)?;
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
    shown: Option<&str>,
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
        let body = stock_body(model, shown, body.parse().map_err(|_| "missing solid")?)?;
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
    Setup {
        stock: [f64; 3],
        platform: Option<[f64; 3]>,
    },
    Print(additive::Action),
    Nest(nesting::Action),
    Folder,
    Cut {
        strategy: Strategy,
        cutter: Cutter,
    },
    Generate,
    Time,
    Program(output::Program),
    Sheet,
    Post(output::Post),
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
        if let Some(action) = nesting::Action::start(id, doc) {
            return Ok(Self {
                target: None,
                request: Request::Nest(action?),
                doc: doc.id(),
                revision: doc.design().state_revision(),
                name: String::new(),
                title: crate::labels::label(id),
            });
        }
        let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_string())?;
        let print = additive::Action::start(id);
        let mut request = match id {
            SETUP => Request::Setup {
                stock: [1., 1., 0.],
                platform: None,
            },
            FOLDER => Request::Folder,
            PROGRAM => Request::Program(output::Program::default()),
            POST => Request::Post(output::Post::default()),
            SHEET => Request::Sheet,
            GENERATE if !container(cam).is_some_and(|id| additive::is_setup(cam, id)) => {
                Request::Generate
            }
            _ if print.is_some() => Request::Print(print.ok_or("unknown additive action")?),
            TIME => Request::Time,
            _ => Request::Cut {
                strategy: strategy(id).ok_or("unknown machining strategy")?,
                cutter: Cutter::default(),
            },
        };
        let target = if matches!(request, Request::Print(_)) {
            Some(
                container(cam)
                    .into_iter()
                    .chain(cam.setups().into_iter().rev())
                    .find(|&id| additive::is_setup(cam, id))
                    .ok_or("create an additive setup first")?,
            )
        } else if id == POST {
            Some(
                *cam.nc_programs()
                    .last()
                    .ok_or("create an NC program first")?,
            )
        } else {
            container(cam)
        };
        if let Request::Print(additive::Action::Slices(settings)) = &mut request
            && let Some(prior) = target.and_then(|r| additive::settings(cam, r))
        {
            *settings = prior;
        }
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
        if let Request::Nest(action) = &self.request {
            return Ok(format!("{} · {}", self.title, action.run(doc)?));
        }
        let picks: Vec<_> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let shown = sheet_models::shown(doc);
        let shown = shown.as_deref();
        let (cam, model) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
        let result = match &self.request {
            Request::Nest(_) => unreachable!("nest requests run on the document"),
            Request::Print(action) => action.run(
                cam,
                model,
                self.target.ok_or("select an additive setup")?,
                &self.name,
            )?,
            Request::Setup { stock, platform } => {
                if stock.iter().any(|x| !x.is_finite() || *x < 0.) {
                    return Err("invalid stock allowance".into());
                }
                let mut setup = cam.create_setup_input(if platform.is_some() {
                    OperationTypes::AdditiveOperation
                } else {
                    OperationTypes::MillingOperation
                });
                setup.models = model_selection(model, shown, &picks)?;
                if setup.models.is_empty() {
                    return Err("select a model body".into());
                }
                setup.name = self.name.trim().to_owned();
                if let Some(size) = platform {
                    setup.machine = Some(additive::machine(*size)?);
                } else {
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
                assign_geometry(cam, setup, model, shown, &mut operation.parameters, &picks)?;
                let id = cam
                    .add_operation(parent, operation, model)
                    .map_err(|e| e.message)?;
                cam.object(id).map_err(|e| e.message)?.name.clone()
            }
            Request::Program(options) => {
                options.create(cam, self.target.ok_or("select a setup")?, &self.name)?
            }
            Request::Post(_) | Request::Sheet => {
                let post = if let Request::Post(settings) = &self.request {
                    Some(settings)
                } else {
                    None
                };
                output::export(
                    cam,
                    self.target.ok_or("select a program or setup")?,
                    post,
                    |name| rfd::FileDialog::new().set_file_name(name).save_file(),
                    &mut crate::saving::confirm,
                )?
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
fn folder_choices(
    ui: &mut egui::Ui,
    cam: &CamDocument,
    root: ObjectId,
    target: &mut Option<ObjectId>,
) {
    let Ok(children) = cam.children(root) else {
        return;
    };
    for &key in children {
        if let Ok(folder) = cam.object(key)
            && matches!(folder.kind, cw_cam::document::ObjectKind::Folder)
        {
            ui.indent(key, |ui| {
                ui.selectable_value(target, Some(key), &folder.name);
                folder_choices(ui, cam, key, target);
            });
        }
    }
}

impl Dialog {
    fn show(&mut self, ui: &mut egui::Ui, cam: &CamDocument) {
        if let Request::Nest(action) = &mut self.request {
            action.show(ui);
            return;
        }
        if !matches!(self.request, Request::Setup { .. }) {
            let name = self
                .target
                .and_then(|k| cam.object(k).ok())
                .map_or("", |o| o.name.as_str());
            let print = matches!(self.request, Request::Print(_));
            let programs = matches!(self.request, Request::Post(_) | Request::Sheet);
            let program_only = matches!(self.request, Request::Post(_));
            egui::ComboBox::from_label(if program_only {
                "NC program"
            } else if programs {
                "Setup or NC program"
            } else {
                "Setup"
            })
            .selected_text(name)
            .show_ui(ui, |ui| {
                if programs {
                    for &id in cam.nc_programs() {
                        if let Ok(program) = cam.object(id) {
                            ui.selectable_value(&mut self.target, Some(id), &program.name);
                        }
                    }
                    if program_only {
                        return;
                    }
                }
                for id in cam.setups() {
                    if print && !additive::is_setup(cam, id) {
                        continue;
                    }
                    if print && let Ok(root) = cam.object(id) {
                        ui.selectable_value(&mut self.target, Some(id), &root.name);
                        continue;
                    }
                    if let Ok(entry) = cam.object(id) {
                        ui.selectable_value(&mut self.target, Some(id), &entry.name);
                        folder_choices(ui, cam, id, &mut self.target);
                    }
                }
            });
        }
        if !matches!(&self.request, Request::Print(action) if !action.creates())
            && !matches!(
                self.request,
                Request::Generate | Request::Time | Request::Post(_) | Request::Sheet
            )
        {
            ui.horizontal(|ui| {
                ui.label("Name");
                ui.text_edit_singleline(&mut self.name);
            });
        }
        match &mut self.request {
            Request::Folder | Request::Nest(_) => {}
            Request::Program(program) => program.show(ui),
            Request::Post(post) => post.show(ui),
            Request::Sheet => {}
            Request::Print(action) => {
                if let Some(root) = self.target {
                    action.show(ui, cam, root);
                }
            }
            Request::Setup { stock, platform } => {
                let mut print = platform.is_some();
                ui.horizontal(|ui| {
                    ui.label("Operation type");
                    ui.selectable_value(&mut print, false, "Milling");
                    ui.selectable_value(&mut print, true, "Additive");
                });
                if print {
                    let size = platform.get_or_insert(
                        cw_cam::additive::Platform::generic_fff()
                            .size
                            .map(|x| x * 10.),
                    );
                    for (label, v) in ["Width", "Depth", "Height"].into_iter().zip(size) {
                        length(ui, label, v, "mm");
                    }
                    return;
                }
                *platform = None;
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
        self.stock_preview = None;
        if id == SIMULATE {
            self.machining_input = None;
            match Preview::open(doc) {
                Ok(view) => self.stock_preview = Some(view),
                Err(msg) => self.status = msg,
            }
            return true;
        }
        if id == nesting::GENERATE {
            self.status = match nesting::generate_selected(doc) {
                Ok(done) => format!("{} · {done}", crate::labels::label(id)),
                Err(reason) => reason,
            };
            return true;
        }
        if id == sheet_models::CREATE {
            self.status = match sheet_models::create_selected(doc) {
                Ok(done) => format!("{} · {done}", crate::labels::label(id)),
                Err(reason) => reason,
            };
            return true;
        }
        if id == nesting::EXPORT {
            let dialog = |folder: Option<&std::path::Path>| {
                let dialog = rfd::FileDialog::new()
                    .set_title("Export")
                    .add_filter("AutoCAD DXF Files", &["dxf"]);
                match folder {
                    Some(f) => dialog.set_directory(f),
                    None => dialog,
                }
            };
            let done = nesting::export_selected(
                doc,
                |folder, name| dialog(folder).set_file_name(name).save_file(),
                |folder| dialog(folder).pick_folder(),
                &mut crate::saving::confirm,
            );
            self.status = match done {
                Ok(files) => format!("Exported {files}"),
                Err(reason) => reason,
            };
            return true;
        }
        match Dialog::start(doc, id) {
            Ok(input) => self.machining_input = Some(input),
            Err(reason) => self.status = reason,
        }
        true
    }

    pub(crate) fn machining_window(&mut self, ctx: &egui::Context) {
        self.play_stock(ctx);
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
                    if matches!(&input.request,Request::Print(action) if action.preview()) {
                        cancel = ui.button("Close").clicked();
                        return;
                    }
                    let invalid = match &input.request {
                        Request::Nest(action) => action.invalid(),
                        _ => None,
                    };
                    apply = ui
                        .add_enabled(invalid.is_none(), egui::Button::new("OK"))
                        .on_disabled_hover_text(invalid.unwrap_or_default())
                        .clicked();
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        documents::Documents,
        selection::{EntityRef as Selected, Selection},
    };
    use cw_design::{
        Design,
        geometry::{PrimitiveShape, SketchPlane},
    };
    fn part() -> Documents {
        let mut d = Design::new_parametric();
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["40 mm", "30 mm", "10 mm"],
            3,
        )
        .unwrap();
        let mut docs = Documents::new();
        docs.add(d);
        docs
    }
    fn apply(doc: &mut OpenDocument, command: &str) -> String {
        Dialog::start(doc, command).unwrap().run(doc).unwrap()
    }
    #[test]
    fn nc_selection_and_setup_sheet_share_motion_and_reject_stale_jobs() {
        let mut docs = part();
        let doc = docs.active_mut().unwrap();
        for id in [PROGRAM, POST, SHEET] {
            assert!(available(id));
        }
        apply(doc, SETUP);
        assert!(Dialog::start(doc, POST).is_err());
        assert!(Dialog::start(doc, PROGRAM).unwrap().run(doc).is_err());
        apply(doc, &format!("{PREFIX}face"));
        let mut create = Dialog::start(doc, PROGRAM).unwrap();
        create.name = "Top side".into();
        create.request = Request::Program(output::Program {
            by_tool: true,
            inches: true,
        });
        create.run(doc).unwrap();
        let program = Dialog::start(doc, POST).unwrap().target.unwrap();
        let cam = doc.manufacturing().unwrap().0;
        assert_eq!(cam.nc_program_by_name("Top side"), Some(program));
        assert!(cam.output_operations(program).is_err());
        apply(doc, GENERATE);
        let cam = doc.manufacturing().unwrap().0;
        let data = &cam.object(program).unwrap().parameters;
        assert_eq!(data.text("nc_program_unit", &[]).as_deref(), Some("Inches"));
        assert_eq!(data.boolean("nc_program_orderByTool", &[]), Some(true));
        assert!(!cam.nc_program_input_bytes(program).unwrap().is_empty());
        let folder = tempfile::tempdir().unwrap();
        let path = folder.path().join("sheet.html");
        output::export(cam, program, None, |_| Some(path.clone()), &mut |_| false).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("Top side") && text.contains("T1 "));
        let op = cam.output_operations(program).unwrap()[0];
        cam.set_parameter_expression(op, "stepover", "2 mm")
            .unwrap();
        assert!(
            output::export(cam, program, None, |_| Some(path.clone()), &mut |_| false).is_err()
        );
        assert_eq!(std::fs::read_to_string(path).unwrap(), text);
        assert!(cam.nc_program_input_bytes(program).is_err());
        let restored = CamDocument::from_native(&cam.to_native().unwrap()).unwrap();
        assert_eq!(restored.nc_programs(), [program]);
        assert!(restored.output_operations(program).is_err());
    }

    #[test]
    fn a_nest_study_of_the_design_is_created_generated_and_saved() {
        let mut docs = part();
        let doc = docs.active_mut().unwrap();
        assert!(available(nesting::CREATE) && available(nesting::GENERATE));
        assert!(nesting::generate_selected(doc).is_err());
        let study_dialog = |doc: &mut OpenDocument, jobs: f64, calculate: bool| {
            let mut create = Dialog::start(doc, nesting::CREATE).unwrap();
            let Request::Nest(nesting::Action::Create(dialog)) = &mut create.request else {
                panic!("not the study dialog");
            };
            dialog.study.props.insert("jobQuantity".into(), jobs);
            dialog.calculate = calculate;
            create
        };
        // the dialog opens on a job quantity of 0, which OK refuses
        let create = study_dialog(doc, 0., false);
        let Request::Nest(action) = &create.request else {
            unreachable!()
        };
        assert!(action.invalid().is_some());
        assert!(create.run(doc).is_err());
        // closing the dialog leaves the document as it was
        assert!(doc.manufacturing().unwrap().0.nesting.studies.is_empty());
        let status = study_dialog(doc, 1., false).run(doc).unwrap();
        assert!(status.ends_with("Nesting Study.1 · nests: 1"), "{status}");
        let cam = doc.manufacturing().unwrap().0;
        let study = &cam.nesting.studies[0];
        let source = &cam.nesting.sources[0];
        assert_eq!(study.components[0].url, source.url);
        assert_eq!(source.label, "Source File.1");
        assert_eq!(source.material_id, "Steel - 10mm");
        assert_eq!(cam.nesting.materials[1].thickness, 10.0);
        // the study's nest is there, not calculated, and the study manages its nests
        assert_eq!(study.nests[0].label, "Nest.1");
        assert!(study.nests[0].sheets.is_empty());
        assert_eq!(study.props["isAutoManageNests"], 1.0);
        assert_eq!(study.props["jobQuantity"], 1.0);
        // the new material came with an active sheet, which the study uses; the first
        // setup took packaging number 1 for the default stock
        let sheet = &cam.nesting.packagings[1];
        assert_eq!(
            (
                sheet.name.as_str(),
                sheet.material_id.as_str(),
                sheet.is_active
            ),
            ("Packaging.2", "Steel - 10mm", true)
        );
        assert_eq!((sheet.length, sheet.width), (1000., 500.));
        assert_eq!(study.packagings[0].name, "Packaging.2");
        let status = nesting::generate(doc, &[nesting::Target::Study(0)]).unwrap();
        assert!(status.ends_with("Nesting Study.1 · sheets: 1"), "{status}");
        assert!(doc.is_modified());
        // a nest is generated on its own: the study's other nests are left as they are
        let cam = doc.manufacturing().unwrap().0;
        let mut other = cam.nesting.studies[0].nests[0].clone();
        other.label = "Nest.other".into();
        other.sheets.clear();
        cam.nesting.studies[0].nests.push(other);
        let status = nesting::generate(doc, &[nesting::Target::Nest(0, 0)]).unwrap();
        assert!(status.ends_with("Nest.1 · sheets: 1"), "{status}");
        let cam = doc.manufacturing().unwrap().0;
        assert!(cam.nesting.studies[0].nests[1].sheets.is_empty());
        cam.nesting.studies[0].nests.pop();
        assert!(nesting::generate(doc, &[nesting::Target::Nest(0, 5)]).is_err());
        // a nest of a study that is generated whole is not generated again
        let status = nesting::generate(
            doc,
            &[nesting::Target::Study(0), nesting::Target::Nest(0, 0)],
        )
        .unwrap();
        assert!(
            status.ends_with("Nesting Study.1 · sheets: 1") && !status.contains("Nest.1"),
            "{status}"
        );
        let cam = doc.manufacturing().unwrap().0;
        let reopened = CamDocument::from_native(&cam.to_native().unwrap()).unwrap();
        assert_eq!(reopened.nesting.studies, cam.nesting.studies);
        // a second study, generated on OK
        let status = study_dialog(doc, 2., true).run(doc).unwrap();
        assert!(status.ends_with("Nesting Study.2 · sheets: 1"), "{status}");
        let cam = doc.manufacturing().unwrap().0;
        assert_eq!(cam.nesting.studies[1].nests[0].label, "Nest.2");
    }

    #[test]
    fn generate_calculates_the_nest_selected_when_synchronizing_moves_nests() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let t = d
            .add_user_parameter("t", &cw_design::ValueInput::Real(0.4), "cm", "")
            .unwrap();
        for size in [["4 cm", "3 cm", "t"], ["5 cm", "2 cm", "6 mm"]] {
            let o = d
                .add_new_component(root, cw_design::types::translation(0., 0., 0.))
                .unwrap();
            d.activate_occurrence(o).unwrap();
            d.add_primitive(PrimitiveShape::Box, SketchPlane::XY, &size, 3)
                .unwrap();
        }
        let mut docs = Documents::new();
        docs.add(d);
        let doc = docs.active_mut().unwrap();
        let mut create = Dialog::start(doc, nesting::CREATE).unwrap();
        let Request::Nest(nesting::Action::Create(dialog)) = &mut create.request else {
            panic!("not the study dialog");
        };
        dialog.study.props.insert("jobQuantity".into(), 1.);
        dialog.calculate = false;
        create.run(doc).unwrap();
        let nests = |doc: &mut OpenDocument| {
            doc.manufacturing().unwrap().0.nesting.studies[0]
                .nests
                .iter()
                .map(|n| (n.material_id.clone(), n.sheets.len()))
                .collect::<Vec<_>>()
        };
        let before = nests(doc);
        assert_eq!(before.len(), 2);
        let six = before
            .iter()
            .position(|(m, _)| m.ends_with(" 6mm"))
            .unwrap();
        // the 4 mm plate goes to 8 mm: synchronizing removes its nest and adds one for 8 mm,
        // so the 6 mm nest's place in the list changes
        doc.design_mut()
            .set_parameter_expression(t, "8 mm")
            .unwrap();
        nesting::generate(doc, &[nesting::Target::Nest(0, six)]).unwrap();
        let after = nests(doc);
        let calculated: Vec<_> = after
            .iter()
            .filter(|(_, sheets)| *sheets > 0)
            .map(|(m, _)| m.as_str())
            .collect();
        assert_eq!(calculated.len(), 1);
        assert!(calculated[0].ends_with(" 6mm"), "{after:?}");
        assert!(after.iter().any(|(m, _)| m.ends_with(" 8mm")), "{after:?}");
    }

    #[test]
    fn additive_setup_generates_layer_sections_and_local_scene_files() {
        let mut docs = part();
        let doc = docs.active_mut().unwrap();
        let mut setup = Dialog::start(doc, SETUP).unwrap();
        setup.request = Request::Setup {
            stock: [0.; 3],
            platform: Some([250., 210., 230.]),
        };
        setup.run(doc).unwrap();
        for cmd in [
            additive::BUILD,
            additive::SCENE,
            additive::SLICE,
            additive::STATISTICS,
            "IronStrategy_areabar_additive_support",
        ] {
            assert!(available(cmd), "{cmd}");
        }
        assert!(
            Dialog::start(doc, additive::SLICE)
                .unwrap()
                .run(doc)
                .is_err()
        );
        let mut job = Dialog::start(doc, GENERATE).unwrap();
        let Request::Print(additive::Action::Slices(ref mut settings)) = job.request else {
            panic!()
        };
        settings.height = 0.5;
        settings.hatch = Some((2., 0.));
        let root = job.target.unwrap();
        job.run(doc).unwrap();
        let (cam, model) = doc.manufacturing().unwrap();
        assert_eq!(
            cam.machine(root).unwrap().platform.unwrap().1,
            [250., 210., 230.]
        );
        let id = cam.all_operations(Some(root))[0];
        let mut sim = additive::filament::Simulation::default();
        assert!(sim.calculate(cam, root).unwrap().contains("20 part layers"));
        let stack = &cam.additive_build(id).unwrap().0[0].1;
        assert_eq!(stack.layers.len(), 20);
        assert!(stack.layers.iter().any(|l| !l.hatches.is_empty()));
        let folder = tempfile::tempdir().unwrap();
        let file = folder.path().join("part.cli");
        let scene = folder.path().join("part.3mf");
        additive::Action::File
            .export(cam, model, root, |_| Some(file.clone()), &mut |_| false)
            .unwrap();
        assert_eq!(
            std::fs::read_to_string(&file)
                .unwrap()
                .matches("$LAYER/")
                .count(),
            20
        );
        additive::Action::Scene {
            supports: true,
            slices: true,
        }
        .export(cam, model, root, |_| Some(scene.clone()), &mut |_| false)
        .unwrap();
        assert!(std::fs::read(&scene).unwrap().starts_with(b"PK"));
        let mut reloaded = CamDocument::from_native(&cam.to_native().unwrap()).unwrap();
        assert!(reloaded.additive_build(id).is_none());
        reloaded.generate_toolpath(&[root], model).unwrap();
        assert_eq!(reloaded.additive_build(id).unwrap().0[0].1, *stack);
        apply(doc, "IronStrategy_areabar_additive_support");
        apply(doc, GENERATE);
        assert!(apply(doc, additive::STATISTICS).contains("layers"));
        let cam = doc.manufacturing().unwrap().0;
        let ops = cam.all_operations(Some(root));
        assert_eq!(ops.len(), 2);
        assert_eq!(ops[1], id);
        assert_eq!(cam.additive_build(id).unwrap().0[0].1.layers.len(), 20);
    }
    #[test]
    fn desktop_stock_playback_rewinds_the_generated_setup_and_rejects_stale_motion() {
        let mut docs = part();
        let doc = docs.active_mut().unwrap();
        apply(doc, SETUP);
        assert!(Preview::open(doc).is_err());
        let face = format!("{PREFIX}face");
        apply(doc, &face);
        apply(doc, GENERATE);
        let mut cut = Preview::open(doc).unwrap();
        cut.pause_on_contact = false;
        let n = cut.frames.command_count();
        let uncut = cut.frames.initial().volume();
        cut.seek(n).unwrap();
        assert!(!cut.triangles.is_empty());
        let remaining = cut.frames.current().volume();
        assert!(remaining > 0. && remaining < uncut);
        assert!((uncut - remaining - cut.removed).abs() < 1e-8);
        cut.seek(0).unwrap();
        assert_eq!(cut.frames.current(), cut.frames.initial());
        cut.seek(n).unwrap();
        assert!((cut.frames.current().volume() - remaining).abs() < 1e-9);
        let cam = doc.manufacturing().unwrap().0;
        let op = cam.all_operations(None)[0];
        cam.set_parameter_expression(op, "stepover", "2.2 mm")
            .unwrap();
        assert!(Preview::open(doc).is_err());
    }
    #[test]
    fn native_setup_drives_the_active_mill_and_times_only_current_paths() {
        let mut docs = part();
        let doc = docs.active_mut().unwrap();
        let id = format!("{PREFIX}face");
        assert!(Dialog::start(doc, &id).is_err());
        apply(doc, SETUP);
        let setup = doc.manufacturing().unwrap().0.active().unwrap();
        let draft = Dialog::start(doc, &id).unwrap();
        apply(doc, FOLDER);
        let parent = doc.manufacturing().unwrap().0.active().unwrap();
        let mut operation = Dialog::start(doc, &id).unwrap();
        operation.name = "Surface".into();
        let Request::Cut { cutter, .. } = &mut operation.request else {
            unreachable!()
        };
        cutter.number = 7;
        cutter.diameter = 8.;
        cutter.feed = 600.;
        operation.run(doc).unwrap();
        assert_eq!(
            doc.manufacturing()
                .unwrap()
                .0
                .all_operations(Some(parent))
                .len(),
            1
        );
        assert!(draft.run(doc).is_ok());
        apply(doc, GENERATE);
        let cam = doc.manufacturing().unwrap().0;
        let ops = cam.all_operations(Some(setup));
        assert_eq!(ops.len(), 2);
        let key = ops[0];
        assert!(cam.is_toolpath_valid(key));
        let path = cam.toolpath(key).unwrap();
        assert!(!path.moves.is_empty());
        let obj = cam.object(key).unwrap();
        assert_eq!(obj.name, "Surface");
        let tool = obj.tool.as_ref().unwrap();
        assert_eq!(tool.number, 7);
        assert!((tool.geometry.cutter_diameter - 0.8).abs() < 1e-8);
        assert_eq!(tool.default_preset().unwrap().cutting_feed, 600.);
        let restored = CamDocument::from_native(&cam.to_native().unwrap()).unwrap();
        assert_eq!(restored.all_operations(Some(parent)), [key]);
        assert_eq!(restored.object(key).unwrap().name, "Surface");
        assert!(apply(doc, TIME).contains("min"));
        let cam = doc.manufacturing().unwrap().0;
        cam.set_parameter_expression(key, "stepover", "3 mm")
            .unwrap();
        assert!(Dialog::start(doc, TIME).unwrap().run(doc).is_err());
        apply(doc, GENERATE);
        assert!(doc.manufacturing().unwrap().0.is_toolpath_valid(key));
    }

    #[test]
    fn native_pocket_receives_the_picked_plane_and_stale_picks_cannot_add_operations() {
        let mut docs = part();
        let doc = docs.active_mut().unwrap();
        apply(doc, SETUP);
        let bodies = doc.design().solid_bodies();
        let face = bodies[0]
            .faces()
            .into_iter()
            .find(|&f| {
                let model = doc.manufacturing().unwrap().1;
                let id = model
                    .solid_boundary(
                        &model.solid_instances(0)[0],
                        EntityKind::BRepFace,
                        f.index() as usize,
                    )
                    .unwrap();
                cw_cam::model::DesignModel::planar_normal(model, &id).is_some_and(|n| n.z > 0.99)
            })
            .unwrap();
        let pick = |n: u32| Selection::new(Selected::new("Faces", format!("face:0:{n}")), None);
        doc.selection.add(pick(face.index()));
        let cmd = format!("{PREFIX}pocket2d");
        apply(doc, &cmd);
        apply(doc, GENERATE);
        let cam = doc.manufacturing().unwrap().0;
        let setup = cam.active().unwrap();
        let operations = cam.all_operations(Some(setup));
        let first = cam.toolpath(operations[0]).unwrap().feed_distance();
        assert!(first > 0.);
        doc.selection.clear();
        doc.selection.add(pick(u32::MAX));
        assert!(Dialog::start(doc, &cmd).unwrap().run(doc).is_err());
        let cam = doc.manufacturing().unwrap().0;
        assert_eq!(cam.all_operations(Some(setup)), operations);
        assert_eq!(cam.toolpath(operations[0]).unwrap().feed_distance(), first);
    }
}
