//! Nest studies of the design's flat parts: the Create Nest Study dialog, which edits a new
//! study of every nestable component and generates its nests on OK when asked, and Generate,
//! which calculates the studies and nests selected in the browser.
use super::library::{LIBRARY, LibraryDialog};
use super::*;
use crate::saving::{Ask, Target as FileTarget};
use cw_cam::nesting::design_source;
use cw_cam::nesting::dxf::sheet_file_names;
use cw_cam::nesting::model::{
    NestingAsset, PackagingEntry, StudyRecord, UNLIMITED_INVENTORY, write_double,
};
use cw_cam::nesting::settings;
use cw_design::export::place::Consent;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// Create Nest Study.
pub(super) const CREATE: &str = "MSFNestPrepareNestCmd";
/// Generate the nests of a study.
pub(super) const GENERATE: &str = "MSF.MAGNestCalculateCmd.Generate";
/// Export the result sheets selected in the browser.
pub(super) const EXPORT: &str = "SDK.MAGNestExportCmd.FusionExport";

/// The corner positions a study can push its parts to, by engine value, in menu order.
const CORNERS: [(f64, &str); 4] = [
    (1., "Upper right"),
    (2., "Upper left"),
    (3., "Lower left"),
    (4., "Lower right"),
];
/// The remnant optimizations, by engine value, in menu order.
const REMNANTS: [(f64, &str); 3] = [
    (1., "Minimize length"),
    (2., "Minimize width"),
    (3., "Minimize length x width"),
];
/// The packaging usage methods, by engine value, in menu order.
const USAGE: [(f64, &str); 3] = [(0., "As Listed"), (1., "Best Mix"), (2., "Best Size")];

/// A tab of the Create Nest Study dialog.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Tab {
    Study,
    Shape,
    Packaging,
    GlobalParameters,
    Output,
}

/// The Create Nest Study dialog: the new study as it will be made, on a copy of the asset
/// the design's sources were brought into.
pub(super) struct StudyDialog {
    /// The asset with the new study made, as the dialog shows it.
    draft: NestingAsset,
    /// The new study, as edited.
    pub(super) study: StudyRecord,
    pub(super) tab: Tab,
    /// Generate the nests on OK.
    pub(super) calculate: bool,
    /// Bind all shapes to sources.
    pub(super) bind: bool,
    /// The selected row of the packagings in the study.
    used_row: Option<usize>,
    /// The inventory cell being typed in: its row and text.
    inventory_text: Option<(usize, String)>,
    /// Whether the desired yield, as last changed, is out of its range.
    yield_invalid: bool,
}

/// The tolerance of the command inputs' range checks.
const LIMIT_TOLERANCE: f64 = 1e-8;

/// Whether a desired yield (%) is within the input's range: above 0 and at most 99.
fn yield_valid(percent: f64) -> bool {
    let above_zero = (percent - 0.).abs() >= LIMIT_TOLERANCE && percent > 0.;
    let at_most = (percent - 99.).abs() < LIMIT_TOLERANCE || percent < 99.;
    above_zero && at_most
}

/// Whether a single job quantity is a positive whole number of at least 1.
fn job_quantity_valid(jobs: f64) -> bool {
    jobs >= 1. && jobs.fract() == 0.
}

/// A study or nest to generate.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Target {
    Study(usize),
    Nest(usize, usize),
}

pub(super) enum Action {
    /// A new study of every nestable component.
    Create(Box<StudyDialog>),
    /// The process material library.
    Library(Box<LibraryDialog>),
}

fn choice(ui: &mut egui::Ui, label: &str, value: &mut f64, items: &[(f64, &str)]) {
    // A value no item has shows the first item and is kept until one is chosen.
    let shown = items
        .iter()
        .find(|(v, _)| v == value)
        .unwrap_or(&items[0])
        .1;
    ui.label(label);
    egui::ComboBox::from_id_salt(label)
        .selected_text(shown)
        .show_ui(ui, |ui| {
            for &(v, text) in items {
                ui.selectable_value(value, v, text);
            }
        });
    ui.end_row();
}

fn prop<'a>(study: &'a mut StudyRecord, name: &str) -> &'a mut f64 {
    study.props.entry(name.into()).or_default()
}

fn flag(ui: &mut egui::Ui, study: &mut StudyRecord, label: &str, name: &str) {
    let value = prop(study, name);
    let mut on = *value == 1.;
    ui.label(label);
    if ui.checkbox(&mut on, "").changed() {
        *value = if on { 1. } else { 0. };
    }
    ui.end_row();
}

/// Writes each study property the dialog changed through the engine's property writer, so
/// the value is remembered for the application as the engine remembers every write.
fn remember_edits(before: &BTreeMap<String, f64>, study: &mut StudyRecord) {
    let changed: Vec<(String, f64)> = study
        .props
        .iter()
        .filter(|(name, value)| before.get(*name) != Some(*value))
        .map(|(name, value)| (name.clone(), *value))
        .collect();
    for (name, value) in changed {
        match before.get(&name) {
            Some(old) => study.props.insert(name.clone(), *old),
            None => study.props.remove(&name),
        };
        write_double(&mut study.props, false, "NestStudy", &name, value);
    }
}

/// An inventory cell: the count typed in, or chosen from the recently entered counts, the
/// cell's own and unlimited. Only digits and the unlimited sign can be typed; the text is
/// read when the cell is left, and text that is no count leaves the inventory as it was.
fn inventory_cell(
    ui: &mut egui::Ui,
    row: usize,
    inventory: &mut i32,
    editing: &mut Option<(usize, String)>,
) {
    let shown = if *inventory == UNLIMITED_INVENTORY {
        settings::UNLIMITED_TEXT.to_string()
    } else {
        inventory.to_string()
    };
    ui.horizontal(|ui| {
        let mut text = match editing {
            Some((r, t)) if *r == row => t.clone(),
            _ => shown.clone(),
        };
        let before = text.clone();
        let field = ui.add(
            egui::TextEdit::singleline(&mut text)
                .id_salt(("nest inventory text", row))
                .desired_width(56.),
        );
        // an edit the validator finds invalid is refused
        if settings::quantity_input(&text) == settings::QuantityInput::Invalid {
            text = before;
        }
        if field.lost_focus() {
            if let Some(v) = settings::accept_quantity(&text) {
                *inventory = v;
            }
            *editing = None;
        } else if field.has_focus() {
            *editing = Some((row, text));
        }
        egui::ComboBox::from_id_salt(("nest inventory", row))
            .selected_text("")
            .width(16.)
            .show_ui(ui, |ui| {
                for choice in settings::quantity_choices(*inventory) {
                    if ui.selectable_label(choice == shown, &choice).clicked()
                        && let Some(v) = settings::accept_quantity(&choice)
                    {
                        *inventory = v;
                    }
                }
            });
    });
}

/// A length (mm) as the dialog's tables show it: six significant digits, the whole part
/// grouped by thousands (`1,000mm`).
fn mm(v: f64) -> String {
    let text = cw_cam::sim::format::format_g(v, 6);
    let (sign, digits) = text
        .strip_prefix('-')
        .map_or(("", text.as_str()), |d| ("-", d));
    let (whole, fraction) = digits.split_at(digits.find('.').unwrap_or(digits.len()));
    if !whole.bytes().all(|b| b.is_ascii_digit()) {
        return format!("{text}mm");
    }
    let mut grouped = String::new();
    for (i, c) in whole.chars().enumerate() {
        if i > 0 && (whole.len() - i) % 3 == 0 {
            grouped.push(',');
        }
        grouped.push(c);
    }
    format!("{sign}{grouped}{fraction}mm")
}

/// The name of the component a source path ends in (`A:1+Plate:2` → `Plate`).
fn shape_name(path: &str) -> &str {
    let last = path.rsplit('+').next().unwrap_or(path);
    last.rsplit_once(':').map_or(last, |(name, _)| name)
}

/// The width and height (mm) of a closed outline's bounding box.
fn extent(outline: &[(f64, f64)]) -> (f64, f64) {
    if outline.is_empty() {
        return (0., 0.);
    }
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for &(x, y) in outline {
        x0 = x0.min(x);
        y0 = y0.min(y);
        x1 = x1.max(x);
        y1 = y1.max(y);
    }
    (x1 - x0, y1 - y0)
}

impl StudyDialog {
    fn start(doc: &mut OpenDocument) -> Result<Self, String> {
        let z_up = doc.scene.up == cw_math::Vector3::Z;
        let (sources, materials) = design_source::nest_sources(doc.design(), z_up);
        let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
        let mut draft = cam.nesting.clone();
        design_source::apply(&mut draft, sources, materials);
        let index = draft
            .create_study_with(true, |_| {})
            .ok_or("nesting cannot be prepared")?;
        let study = draft.studies[index].clone();
        Ok(Self {
            draft,
            study,
            tab: Tab::Study,
            calculate: true,
            bind: true,
            used_row: None,
            inventory_text: None,
            yield_invalid: false,
        })
    }

    /// Why OK cannot be pressed (`None`: it can).
    pub(super) fn invalid(&self) -> Option<&'static str> {
        let jobs = self.study.props.get("jobQuantity").copied().unwrap_or(0.);
        if self.study.single_job_quantity && !job_quantity_valid(jobs) {
            return Some("the job quantity must be a whole number of at least 1");
        }
        if self.yield_invalid {
            return Some("the desired yield must be above 0 and at most 99 %");
        }
        if !self.study.single_job_quantity
            && self.study.components.iter().any(|c| c.job_quantity < 1)
        {
            return Some("every job quantity must be at least 1");
        }
        None
    }

    fn show(&mut self, ui: &mut egui::Ui) {
        self.show_with(ui, Self::show_tabs);
    }

    /// Takes a desired yield (%) the user entered. Its range is checked when it is changed,
    /// not as the study set it.
    fn change_yield(&mut self, percent: f64) {
        self.study
            .props
            .insert("desiredYield".into(), percent / 100.);
        self.yield_invalid = !yield_valid(percent);
    }

    /// Shows the dialog with `tabs`, then writes the properties it changed.
    fn show_with(&mut self, ui: &mut egui::Ui, tabs: impl FnOnce(&mut Self, &mut egui::Ui)) {
        let before = self.study.props.clone();
        tabs(self, ui);
        remember_edits(&before, &mut self.study);
    }

    fn show_tabs(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            for (tab, text) in [
                (Tab::Study, "Study"),
                (Tab::Shape, "Shape"),
                (Tab::Packaging, "Packaging"),
                (Tab::GlobalParameters, "Global Parameters"),
                (Tab::Output, "Output"),
            ] {
                ui.selectable_value(&mut self.tab, tab, text);
            }
        });
        ui.separator();
        match self.tab {
            Tab::Study => self.show_study(ui),
            Tab::Shape => self.show_shapes(ui),
            Tab::Packaging => self.show_packaging(ui),
            Tab::GlobalParameters => self.show_parameters(ui),
            Tab::Output => {
                egui::Grid::new("nest output")
                    .num_columns(2)
                    .show(ui, |ui| {
                        let s = &mut self.study;
                        flag(ui, s, "Create manufacturing model", "isAutoCreateModel");
                        flag(ui, s, "Include stock", "isIncludeStock");
                    });
            }
        }
    }

    fn show_study(&mut self, ui: &mut egui::Ui) {
        let draft = &self.draft;
        let s = &mut self.study;
        egui::Grid::new("nest study").num_columns(2).show(ui, |ui| {
            ui.label("Comments");
            ui.text_edit_singleline(&mut s.comment);
            ui.end_row();
            ui.label("Job Quantity");
            egui::ComboBox::from_id_salt("Job Quantity")
                .selected_text(if s.single_job_quantity {
                    "Single value"
                } else {
                    "Multi-value"
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut s.single_job_quantity, true, "Single value")
                        .on_hover_text("Creates a number of complete assemblies.");
                    ui.selectable_value(&mut s.single_job_quantity, false, "Multi-value")
                        .on_hover_text(
                            "Creates specific numbers of each individual source within the nest.",
                        );
                });
            ui.end_row();
            if s.single_job_quantity {
                ui.label("");
                let jobs = prop(s, "jobQuantity");
                let field = ui.add(egui::DragValue::new(jobs).speed(1).range(0..=i32::MAX));
                if !job_quantity_valid(*jobs) {
                    field.highlight();
                }
                ui.end_row();
            }
        });
        if !s.single_job_quantity {
            egui::Grid::new("nest job quantities")
                .num_columns(2)
                .striped(true)
                .show(ui, |ui| {
                    ui.strong("Source");
                    ui.strong("Job QTY");
                    ui.end_row();
                    for c in &mut s.components {
                        let name = draft.source(&c.url).map_or("", |x| x.label.as_str());
                        ui.label(name);
                        ui.add(egui::DragValue::new(&mut c.job_quantity).range(1..=i32::MAX));
                        ui.end_row();
                    }
                });
        }
        egui::Grid::new("nest study options")
            .num_columns(2)
            .show(ui, |ui| {
                ui.label("Stack size");
                ui.add(egui::DragValue::new(prop(s, "stackSize")).range(0..=i32::MAX));
                ui.end_row();
                ui.label("Automatically calculate nest");
                ui.checkbox(&mut self.calculate, "").on_hover_text(
                    "Generates the nests as soon as you click OK. Otherwise, the nests\n\
                     will be added to the browser, and each can be generated later\n\
                     when you choose to.",
                );
                ui.end_row();
                flag(ui, s, "Automatic manage nest", "isAutoManageNests");
            });
    }

    fn show_shapes(&mut self, ui: &mut egui::Ui) {
        let draft = &self.draft;
        let s = &mut self.study;
        ui.checkbox(&mut self.bind, "Bind all shapes to sources");
        egui::ScrollArea::horizontal().show(ui, |ui| {
            egui::Grid::new("nest shapes")
                .num_columns(7)
                .striped(true)
                .show(ui, |ui| {
                    for head in [
                        "",
                        "Source",
                        "Shape",
                        "Material",
                        "Thickness",
                        "Max X",
                        "Max Y",
                    ] {
                        ui.strong(head);
                    }
                    ui.end_row();
                    for c in &s.components {
                        let Some(src) = draft.source(&c.url) else {
                            continue;
                        };
                        let mut on = !s.ignored_shapes.contains(&c.url);
                        if ui.checkbox(&mut on, "").changed() {
                            if on {
                                s.ignored_shapes.retain(|u| *u != c.url);
                            } else {
                                s.ignored_shapes.push(c.url.clone());
                            }
                        }
                        let shape = src.occurrence.as_deref().map_or("", shape_name);
                        ui.label(format!("{} ({shape})", src.label));
                        ui.label(shape);
                        let material = draft.material(&src.material_id);
                        ui.label(material.map_or("", |m| m.material_type.as_str()));
                        ui.label(material.map_or(String::new(), |m| mm(m.thickness)));
                        let (w, h) = extent(&src.outline);
                        ui.label(mm(w));
                        ui.label(mm(h));
                        ui.end_row();
                    }
                });
        });
        let selected = s
            .components
            .iter()
            .filter(|c| !s.ignored_shapes.contains(&c.url))
            .count();
        let mut all = selected == s.components.len();
        if ui
            .checkbox(&mut all, format!("{selected} shapes selected"))
            .changed()
        {
            s.ignored_shapes = if all {
                Vec::new()
            } else {
                s.components.iter().map(|c| c.url.clone()).collect()
            };
        }
        ui.label(format!("{} parts to be nested", draft.parts_to_nest(s)));
    }

    fn show_packaging(&mut self, ui: &mut egui::Ui) {
        let draft = &self.draft;
        let s = &mut self.study;
        ui.label("In this study");
        let mut remove = None;
        egui::Grid::new("nest used packaging")
            .num_columns(6)
            .striped(true)
            .show(ui, |ui| {
                for head in [
                    "Packaging",
                    "Material ID",
                    "Length",
                    "Width",
                    "Inventory QTY",
                    "",
                ] {
                    ui.strong(head);
                }
                ui.end_row();
                for (i, p) in s.packagings.iter_mut().enumerate() {
                    if ui
                        .selectable_label(self.used_row == Some(i), &p.name)
                        .clicked()
                    {
                        self.used_row = Some(i);
                    }
                    ui.label(&p.material_id);
                    ui.label(mm(p.length));
                    ui.label(mm(p.width));
                    inventory_cell(ui, i, &mut p.inventory, &mut self.inventory_text);
                    if ui.small_button("✕").clicked() {
                        remove = Some(i);
                    }
                    ui.end_row();
                }
            });
        if let Some(i) = remove {
            let p = s.packagings.remove(i);
            s.ignored_packagings.push((p.name, p.material_id));
            self.used_row = None;
        }
        ui.horizontal(|ui| {
            let row = self.used_row.filter(|&i| i < s.packagings.len());
            if ui
                .add_enabled(row.is_some_and(|i| i > 0), egui::Button::new("⏶"))
                .clicked()
                && let Some(i) = row
            {
                s.packagings.swap(i, i - 1);
                self.used_row = Some(i - 1);
            }
            if ui
                .add_enabled(
                    row.is_some_and(|i| i + 1 < s.packagings.len()),
                    egui::Button::new("⏷"),
                )
                .clicked()
                && let Some(i) = row
            {
                s.packagings.swap(i, i + 1);
                self.used_row = Some(i + 1);
            }
        });
        ui.label("Available");
        let materials: Vec<&str> = s
            .components
            .iter()
            .filter_map(|c| draft.source(&c.url))
            .map(|x| x.material_id.as_str())
            .collect();
        for p in draft
            .packagings
            .iter()
            .filter(|p| p.is_active && materials.contains(&p.material_id.as_str()))
        {
            let text = format!("{} ({})", p.name, p.material_id);
            if ui.selectable_label(false, text).double_clicked() {
                add_packaging(s, p);
            }
        }
        egui::Grid::new("nest usage").num_columns(2).show(ui, |ui| {
            choice(
                ui,
                "Packaging usage method",
                prop(s, "packagingUsageRule"),
                &USAGE,
            );
        });
    }

    fn show_parameters(&mut self, ui: &mut egui::Ui) {
        let yield_invalid = self.yield_invalid;
        let mut entered_yield = None;
        let s = &mut self.study;
        egui::Grid::new("nest parameters")
            .num_columns(2)
            .show(ui, |ui| {
                choice(ui, "Corner position", prop(s, "cornerPosition"), &CORNERS);
                ui.label("Minimum compute time");
                ui.add(egui::DragValue::new(prop(s, "minRunTime")).suffix(" s"));
                ui.end_row();
                ui.label("Maximum compute time");
                ui.add(egui::DragValue::new(prop(s, "maxRunTime")).suffix(" s"));
                ui.end_row();
                ui.label("Desired yield (%)");
                let mut percent = *prop(s, "desiredYield") * 100.;
                let field = ui.add(egui::DragValue::new(&mut percent).fixed_decimals(2));
                if field.changed() {
                    entered_yield = Some(percent);
                }
                if entered_yield.map_or(yield_invalid, |p| !yield_valid(p)) {
                    field.highlight();
                }
                ui.end_row();
                choice(
                    ui,
                    "Remnant optimization",
                    prop(s, "requestedMinimization"),
                    &REMNANTS,
                );
            });
        if let Some(percent) = entered_yield {
            self.change_yield(percent);
        }
    }

    /// Makes the study on the document; the status line it reports.
    fn run(&self, doc: &mut OpenDocument) -> Result<String, String> {
        if let Some(reason) = self.invalid() {
            return Err(reason.into());
        }
        let z_up = doc.scene.up == cw_math::Vector3::Z;
        let (sources, materials) = design_source::nest_sources(doc.design(), z_up);
        let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
        let nesting = &mut cam.nesting;
        design_source::apply(nesting, sources, materials);
        let study = nesting
            .create_study_with(true, |s| {
                let label = std::mem::take(&mut s.label);
                let nests = std::mem::take(&mut s.nests);
                *s = self.study.clone();
                s.label = label;
                s.nests = nests;
            })
            .ok_or("nesting cannot be prepared")?;
        let s = &nesting.studies[study];
        if !self.calculate {
            return Ok(format!("{} · nests: {}", s.label, s.nests.len()));
        }
        let future = nesting.generate_study(study);
        if !future.error.is_empty() {
            return Err(future.error);
        }
        let s = &nesting.studies[study];
        Ok(format!("{} · sheets: {}", s.label, s.sheet_count()))
    }
}

/// Puts an available packaging in the study (at the end), unless it is there already.
fn add_packaging(study: &mut StudyRecord, p: &cw_cam::nesting::model::DocumentPackaging) {
    if study
        .packagings
        .iter()
        .any(|u| u.name == p.name && u.material_id == p.material_id)
    {
        return;
    }
    study
        .ignored_packagings
        .retain(|(n, m)| !(*n == p.name && *m == p.material_id));
    study.packagings.push(PackagingEntry {
        name: p.name.clone(),
        material_id: p.material_id.clone(),
        length: p.length,
        width: p.width,
        inventory: UNLIMITED_INVENTORY,
    });
}

impl Action {
    pub fn start(id: &str, doc: &mut OpenDocument) -> Option<Result<Self, String>> {
        Some(match id {
            CREATE => StudyDialog::start(doc).map(|d| Self::Create(Box::new(d))),
            LIBRARY => doc
                .manufacturing()
                .map(|(cam, _)| Self::Library(Box::new(LibraryDialog::new(&cam.nesting))))
                .map_err(|e| e.message().to_owned()),
            _ => return None,
        })
    }

    /// Why OK cannot be pressed (`None`: it can).
    pub fn invalid(&self) -> Option<String> {
        match self {
            Self::Create(dialog) => dialog.invalid().map(str::to_owned),
            Self::Library(dialog) => dialog.invalid(),
        }
    }

    pub fn show(&mut self, ui: &mut egui::Ui) {
        match self {
            Self::Create(dialog) => dialog.show(ui),
            Self::Library(dialog) => dialog.show(ui),
        }
    }

    /// Runs the action on the document; the status line it reports.
    pub fn run(&self, doc: &mut OpenDocument) -> Result<String, String> {
        match self {
            Self::Create(dialog) => super::sheet_models::synchronized(doc, |doc| dialog.run(doc)),
            Self::Library(dialog) => {
                let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
                dialog.run(&mut cam.nesting)
            }
        }
    }
}

/// Generates the nest studies and nests selected in the browser; the status line it reports.
pub(super) fn generate_selected(doc: &mut OpenDocument) -> Result<String, String> {
    let selection: Vec<_> = doc.selection.iter().cloned().collect();
    let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
    let targets = super::browser::selected_targets(&cam.nesting, selection.iter());
    if targets.is_empty() {
        return Err("select nest studies or nests in the browser".into());
    }
    let done = generate(doc, &targets)?;
    // the sheets a nest had are gone; the studies and nests stay selected
    doc.selection
        .retain(|e| e.category() != super::browser::SHEET);
    Ok(done)
}

/// Exports the result sheets selected in the browser as DXF files in the document's units;
/// the status line it reports. One sheet is saved to the file `save` picks, offered in the
/// folder last exported to under the sheet's name; several are saved in the folder `folder`
/// picks, each under its own name.
pub(super) fn export_selected(
    doc: &mut OpenDocument,
    save: impl FnOnce(Option<&Path>, &str) -> Option<PathBuf>,
    folder: impl FnOnce(Option<&Path>) -> Option<PathBuf>,
    ask: Ask<'_>,
) -> Result<String, String> {
    let units = doc.design().unit_system();
    let selection: Vec<_> = doc.selection.iter().cloned().collect();
    let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
    let sheets = super::browser::selected_sheets(&cam.nesting, selection.iter());
    let names = sheet_file_names(&sheets.iter().map(|s| s.label.clone()).collect::<Vec<_>>());
    let last = settings::last_export_folder().clone();
    let mut targets: Vec<FileTarget> = match names.as_slice() {
        [] => return Err("select nest sheets in the browser".into()),
        [name] => save(last.as_deref(), name)
            .map(|p| {
                FileTarget::from(p).renamed(|p| {
                    if p.extension().is_none() {
                        p.with_extension("dxf")
                    } else {
                        p
                    }
                })
            })
            .into_iter()
            .collect(),
        _ => folder(last.as_deref()).map_or_else(Vec::new, |f| {
            // A folder says nothing of the files in it.
            let names = names.iter();
            names
                .map(|name| FileTarget {
                    path: f.join(name),
                    consent: Consent::default(),
                })
                .collect()
        }),
    };
    // All the files that are there are asked about at once.
    let there: Vec<PathBuf> = targets
        .iter()
        .flat_map(|t| t.consent.refused([&t.path]))
        .collect();
    if !there.is_empty() {
        let asked = Consent::of(&there);
        if !ask(&there) {
            return Err("no file was exported".into());
        }
        for t in &mut targets {
            t.consent.extend(asked.clone());
        }
    }
    let mut paths = Vec::new();
    for (sheet, target) in sheets.iter().zip(targets) {
        let name = target.path.display().to_string();
        let write = |p: &Path| sheet.export_dxf(p, units).map_err(|e| e.message);
        let ((), path) = target
            .write(ask, write)
            .map_err(|e| format!("{name}: {e}"))?;
        paths.push(path);
    }
    if paths.is_empty() {
        return Err("no file was exported".into());
    }
    *settings::last_export_folder() = paths[0].parent().map(Path::to_path_buf);
    settings::persist();
    Ok(paths
        .iter()
        .map(|p| p.display().to_string())
        .collect::<Vec<_>>()
        .join(" · "))
}

/// Generates studies and nests of the document, and brings the manufacturing models in line
/// with the new sheets; the status line it reports.
pub(super) fn generate(doc: &mut OpenDocument, targets: &[Target]) -> Result<String, String> {
    super::sheet_models::synchronized(doc, |doc| calculate(doc, targets))
}

fn calculate(doc: &mut OpenDocument, targets: &[Target]) -> Result<String, String> {
    let z_up = doc.scene.up == cw_math::Vector3::Z;
    let (sources, materials) = design_source::nest_sources(doc.design(), z_up);
    let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
    let nesting = &mut cam.nesting;
    let missing = |t: &Target| match *t {
        Target::Study(i) => i >= nesting.studies.len(),
        Target::Nest(i, j) => nesting.studies.get(i).is_none_or(|s| j >= s.nests.len()),
    };
    if targets.iter().any(missing) {
        return Err("select a nest study".into());
    }
    // The selection names nest objects: a nest is found again by its label once the
    // sources are synchronized, which can add and remove nests; one that is gone is
    // not calculated.
    let labels: Vec<Option<String>> = targets
        .iter()
        .map(|t| match *t {
            Target::Nest(i, j) => Some(nesting.studies[i].nests[j].label.clone()),
            Target::Study(_) => None,
        })
        .collect();
    design_source::apply(nesting, sources, materials);
    let mut done = Vec::new();
    for (&target, label) in targets.iter().zip(&labels) {
        let target = match (target, label) {
            (Target::Nest(i, _), Some(label)) => {
                match nesting.studies[i]
                    .nests
                    .iter()
                    .position(|n| n.label == *label)
                {
                    Some(j) => Target::Nest(i, j),
                    None => continue,
                }
            }
            _ => target,
        };
        let future = match target {
            // a nest of a study generated whole is generated with it
            Target::Nest(i, _) if targets.contains(&Target::Study(i)) => continue,
            Target::Study(i) => nesting.generate_study(i),
            Target::Nest(i, j) => nesting.generate_nest(i, j),
        };
        if !future.error.is_empty() {
            return Err(future.error);
        }
        let s = &nesting.studies[future.study];
        done.push(match target {
            Target::Study(_) => format!("{} · sheets: {}", s.label, s.sheet_count()),
            Target::Nest(_, j) => {
                let n = &s.nests[j];
                format!("{} · sheets: {}", n.label, n.sheets.len())
            }
        });
    }
    Ok(done.join(" · "))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_shape_is_named_by_its_component_and_measured_by_its_outline() {
        assert_eq!(shape_name("A:1+Plate:2"), "Plate");
        assert_eq!(shape_name("Plate:1"), "Plate");
        assert_eq!(shape_name("Plate"), "Plate");
        assert_eq!(
            extent(&[(1., 2.), (41., 2.), (41., 32.), (1., 32.)]),
            (40., 30.)
        );
        assert_eq!(extent(&[]), (0., 0.));
        assert_eq!(mm(2.0), "2mm");
        assert_eq!(mm(500.0), "500mm");
        assert_eq!(mm(1000.0), "1,000mm");
        assert_eq!(mm(1234.5), "1,234.5mm");
        assert_eq!(mm(123456.0), "123,456mm");
        assert_eq!(mm(-2540.25), "-2,540.25mm");
        assert_eq!(mm(1e7), "1e+07mm");
    }

    #[test]
    fn an_available_packaging_is_put_in_the_study_once() {
        let mut study = StudyRecord {
            label: "S".into(),
            props: Default::default(),
            comment: String::new(),
            single_job_quantity: true,
            components: vec![],
            packagings: vec![],
            nests: vec![],
            compute_status: 0,
            ignored_shapes: vec![],
            ignored_packagings: vec![("P".into(), "m".into())],
        };
        let p = cw_cam::nesting::model::DocumentPackaging {
            name: "P".into(),
            material_id: "m".into(),
            length: 10.,
            width: 5.,
            is_active: true,
            cost: 1.,
            remnant_value: 0.,
            details: Default::default(),
        };
        add_packaging(&mut study, &p);
        add_packaging(&mut study, &p);
        assert_eq!(study.packagings.len(), 1);
        assert_eq!(study.packagings[0].inventory, UNLIMITED_INVENTORY);
        assert!(study.ignored_packagings.is_empty());
    }

    #[test]
    fn a_property_the_dialog_changes_is_remembered() {
        use cw_cam::nesting::model::remembered_values;
        remembered_values().insert("NestStudy.dialogTestKept".into(), -1.);
        let mut study = StudyRecord {
            label: "S".into(),
            props: BTreeMap::from([
                ("dialogTestKept".into(), 5.),
                ("dialogTestChanged".into(), 1.),
            ]),
            comment: String::new(),
            single_job_quantity: true,
            components: vec![],
            packagings: vec![],
            nests: vec![],
            compute_status: 0,
            ignored_shapes: vec![],
            ignored_packagings: vec![],
        };
        let before = study.props.clone();
        study.props.insert("dialogTestChanged".into(), 123.);
        study.props.insert("dialogTestAdded".into(), 2.);
        remember_edits(&before, &mut study);
        assert_eq!(study.props["dialogTestChanged"], 123.);
        assert_eq!(study.props["dialogTestAdded"], 2.);
        assert_eq!(study.props["dialogTestKept"], 5.);
        let remembered = remembered_values();
        assert_eq!(remembered["NestStudy.dialogTestChanged"], 123.);
        assert_eq!(remembered["NestStudy.dialogTestAdded"], 2.);
        // an unchanged value is not written
        assert_eq!(remembered["NestStudy.dialogTestKept"], -1.);
    }

    #[test]
    fn a_property_edited_in_the_dialog_is_remembered() {
        use cw_cam::nesting::model::remembered_values;
        let mut dialog = StudyDialog {
            draft: NestingAsset::default(),
            study: StudyRecord {
                label: "S".into(),
                props: BTreeMap::from([("dialogShowTest".into(), 1.)]),
                comment: String::new(),
                single_job_quantity: true,
                components: vec![],
                packagings: vec![],
                nests: vec![],
                compute_status: 0,
                ignored_shapes: vec![],
                ignored_packagings: vec![],
            },
            tab: Tab::Study,
            calculate: true,
            bind: true,
            used_row: None,
            inventory_text: None,
            yield_invalid: false,
        };
        let ctx = egui::Context::default();
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            dialog.show_with(ui, |d, _| {
                d.study.props.insert("dialogShowTest".into(), 9.);
            });
        });
        out.textures_delta.clear();
        assert_eq!(remembered_values()["NestStudy.dialogShowTest"], 9.);
        assert_eq!(dialog.study.props["dialogShowTest"], 9.);
    }

    #[test]
    fn the_inputs_are_checked_against_the_command_s_limits() {
        // desired yield: above 0 and at most 99, within 1e-8
        for (percent, valid) in [
            (0., false),
            (5e-9, false),
            (2e-8, true),
            (-1., false),
            (50., true),
            (99., true),
            (99. + 5e-9, true),
            (99. + 2e-8, false),
            (100., false),
        ] {
            assert_eq!(yield_valid(percent), valid, "{percent}");
        }
        // job quantity: a whole number of at least 1
        for (jobs, valid) in [
            (0., false),
            (1., true),
            (1.5, false),
            (2., true),
            (-1., false),
        ] {
            assert_eq!(job_quantity_valid(jobs), valid, "{jobs}");
        }
        let mut dialog = StudyDialog {
            draft: NestingAsset::default(),
            study: StudyRecord {
                label: "S".into(),
                props: BTreeMap::from([("jobQuantity".into(), 1.), ("desiredYield".into(), 0.)]),
                comment: String::new(),
                single_job_quantity: true,
                components: vec![],
                packagings: vec![],
                nests: vec![],
                compute_status: 0,
                ignored_shapes: vec![],
                ignored_packagings: vec![],
            },
            tab: Tab::GlobalParameters,
            calculate: true,
            bind: true,
            used_row: None,
            inventory_text: None,
            yield_invalid: false,
        };
        // the study's own yield of 0 is not checked; an entered 0 is
        assert_eq!(dialog.invalid(), None);
        dialog.change_yield(0.);
        assert!(dialog.invalid().is_some());
        dialog.change_yield(85.);
        assert_eq!(dialog.invalid(), None);
        assert!((dialog.study.props["desiredYield"] - 0.85).abs() < 1e-12);
        dialog.change_yield(100.);
        assert!(dialog.invalid().is_some());
        assert_eq!(dialog.study.props["desiredYield"], 1.);
        dialog.change_yield(99.);
        // a fractional job quantity cannot be accepted
        dialog.study.props.insert("jobQuantity".into(), 1.5);
        assert!(dialog.invalid().is_some());
        dialog.study.props.insert("jobQuantity".into(), 2.);
        assert_eq!(dialog.invalid(), None);
        // typed into the dialog's fields
        let key = |key: egui::Key, modifiers: egui::Modifiers| egui::Event::Key {
            key,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers,
        };
        let frame = |ctx: &egui::Context, events: Vec<egui::Event>, dialog: &mut StudyDialog| {
            let input = egui::RawInput {
                events,
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| dialog.show(ui));
            out.textures_delta.clear();
        };
        // focuses the `n`th field past the five tabs and types `text` into it
        let type_into = |n: usize, text: &str, dialog: &mut StudyDialog| {
            let ctx = egui::Context::default();
            frame(&ctx, vec![], dialog);
            for _ in 0..5 + n {
                frame(
                    &ctx,
                    vec![key(egui::Key::Tab, egui::Modifiers::NONE)],
                    dialog,
                );
            }
            let typed = vec![
                key(egui::Key::A, egui::Modifiers::COMMAND),
                egui::Event::Text(text.into()),
                key(egui::Key::Enter, egui::Modifiers::NONE),
            ];
            frame(&ctx, typed, dialog);
            frame(&ctx, vec![], dialog);
        };
        // the yield, after the corner position and the two compute times
        type_into(4, "0", &mut dialog);
        assert_eq!(dialog.study.props["desiredYield"], 0.);
        assert!(dialog.invalid().is_some());
        // the stack size, after the comments and the two job quantity fields, spins from 0
        dialog.tab = Tab::Study;
        dialog.study.props.insert("stackSize".into(), 3.);
        type_into(4, "0", &mut dialog);
        assert_eq!(dialog.study.props["stackSize"], 0.);
    }

    #[test]
    fn an_inventory_is_typed_as_a_count_and_read_when_the_cell_is_left() {
        let ctx = egui::Context::default();
        let mut inventory = UNLIMITED_INVENTORY;
        let mut editing = None;
        let frame = |events: Vec<egui::Event>, inventory: &mut i32, editing: &mut _| {
            let input = egui::RawInput {
                events,
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| inventory_cell(ui, 0, inventory, editing));
            out.textures_delta.clear();
        };
        frame(vec![], &mut inventory, &mut editing);
        // Tab moves the focus to the cell's text, its first widget
        let tab = egui::Event::Key {
            key: egui::Key::Tab,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        };
        frame(vec![tab], &mut inventory, &mut editing);
        frame(vec![], &mut inventory, &mut editing);
        let id = ctx.memory(|m| m.focused()).expect("the text has the focus");
        // select the unlimited sign and paste over it: a text the validator finds invalid is
        // refused as a whole
        let all = egui::Event::Key {
            key: egui::Key::A,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::COMMAND,
        };
        frame(
            vec![all.clone(), egui::Event::Text("1x2".into())],
            &mut inventory,
            &mut editing,
        );
        assert_eq!(editing, Some((0, settings::UNLIMITED_TEXT.to_string())));
        // typed key by key, only the letter is refused
        frame(vec![all], &mut inventory, &mut editing);
        for key in ["1", "x", "2"] {
            frame(
                vec![egui::Event::Text(key.into())],
                &mut inventory,
                &mut editing,
            );
        }
        assert_eq!(editing, Some((0, "12".to_string())));
        assert_eq!(inventory, UNLIMITED_INVENTORY);
        ctx.memory_mut(|m| m.surrender_focus(id));
        frame(vec![], &mut inventory, &mut editing);
        frame(vec![], &mut inventory, &mut editing);
        assert_eq!(inventory, 12);
        assert_eq!(editing, None);
        assert_eq!(
            settings::quantity_mru().first().map(String::as_str),
            Some("12")
        );
    }
}
