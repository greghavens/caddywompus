//! The Appearance and Physical Material commands: a palette at the canvas's right with the
//! product's sections (Apply To for appearances, In This Design, Library with its search and
//! categories). Clicking a swatch assigns it to the selected components and bodies, or to
//! the root component when nothing is selected; Close ends the command.

use cw_design::assets::AppearanceOwner;
use eframe::egui;

use crate::browser::NodeKind;
use crate::materials::{self, Entry};
use crate::shell::Shell;

/// The commands this module runs.
pub const IDS: [&str; 2] = ["AppearanceCommand", "PhysicalMaterialCommand"];

/// Which command the palette serves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaterialKind {
    /// Appearance.
    Appearance,
    /// Physical Material.
    Physical,
}

/// The open palette.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MaterialDialog {
    /// The command.
    pub kind: MaterialKind,
    /// Apply To: faces rather than bodies/components (appearances only).
    pub faces: bool,
    /// The library search text.
    pub search: String,
}

impl MaterialDialog {
    /// A new palette for `kind`.
    #[must_use]
    pub const fn new(kind: MaterialKind) -> Self {
        Self {
            kind,
            faces: false,
            search: String::new(),
        }
    }
}

/// What an assignment applies to.
enum Target {
    Root(cw_design::ComponentKey),
    Occurrence(cw_design::OccurrencePath),
    Body(cw_design::BodyKey),
}

fn swatch(ui: &mut egui::Ui, e: &Entry, selected: bool) -> bool {
    ui.horizontal(|ui| {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(16.0, 16.0), egui::Sense::hover());
        let c = |v: f32| {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let b = (v.clamp(0.0, 1.0).powf(1.0 / 2.2) * 255.0) as u8;
            b
        };
        ui.painter().rect_filled(
            rect,
            2.0,
            egui::Color32::from_rgb(c(e.color[0]), c(e.color[1]), c(e.color[2])),
        );
        ui.selectable_label(selected, &e.name).clicked()
    })
    .inner
}

impl Shell {
    /// Opens the palette of `id` when it is Appearance or Physical Material; returns whether
    /// it was.
    pub(crate) fn run_material_command(&mut self, id: &str) -> bool {
        let kind = match id {
            "AppearanceCommand" => MaterialKind::Appearance,
            "PhysicalMaterialCommand" => MaterialKind::Physical,
            _ => return false,
        };
        self.material_dialog = Some(MaterialDialog::new(kind));
        true
    }

    fn material_targets(&self) -> Vec<Target> {
        let mut out: Vec<Target> = self
            .selected_nodes()
            .into_iter()
            .filter_map(|n| match n.kind {
                NodeKind::Document(c) => Some(Target::Root(c)),
                NodeKind::Occurrence(p) => Some(Target::Occurrence(p)),
                NodeKind::Body(b) => Some(Target::Body(b)),
                _ => None,
            })
            .collect();
        if out.is_empty()
            && let Some(doc) = self.app.documents.active()
        {
            out.push(Target::Root(doc.design().root_component_key()));
        }
        out
    }

    fn assign(&mut self, kind: MaterialKind, name: &str) {
        let targets = self.material_targets();
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let design = doc.design_mut();
        let mut failures = Vec::new();
        for t in targets {
            let r = match (kind, t) {
                (MaterialKind::Physical, Target::Root(c)) => {
                    design.set_component_material(c, name)
                }
                (MaterialKind::Physical, Target::Occurrence(p)) => design
                    .occurrence_component(p)
                    .and_then(|c| design.set_component_material(c, name)),
                (MaterialKind::Physical, Target::Body(b)) => design.set_body_material(b, name),
                (MaterialKind::Appearance, Target::Root(_)) => {
                    design.set_appearance(&AppearanceOwner::Root, Some(name))
                }
                (MaterialKind::Appearance, Target::Occurrence(p)) => design.set_appearance(
                    &AppearanceOwner::Occurrence(p.indices().to_vec()),
                    Some(name),
                ),
                (MaterialKind::Appearance, Target::Body(b)) => design.set_appearance(
                    &AppearanceOwner::Body(b.source(), b.ordinal()),
                    Some(name),
                ),
            };
            if let Err(e) = r {
                failures.push(e.message().to_owned());
            }
        }
        if !failures.is_empty() {
            self.status = failures.join("; ");
        }
        self.meshes = None;
    }

    /// The names used in the active design: its materials, or the appearances its
    /// materials and overrides show.
    fn in_this_design(&self, kind: MaterialKind) -> Vec<String> {
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let design = doc.design();
        let libs = materials::libraries();
        match kind {
            MaterialKind::Physical => design.design_materials(),
            MaterialKind::Appearance => {
                let mut out: Vec<String> = Vec::new();
                if let Ok(Some(a)) = design.appearance(&AppearanceOwner::Root) {
                    out.push(a);
                }
                for m in design.design_materials() {
                    if let Some(a) = libs.material(&m).and_then(|m| m.appearance.clone())
                        && !out.contains(&a)
                    {
                        out.push(a);
                    }
                }
                out
            }
        }
    }

    /// Draws the palette.
    pub(crate) fn material_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.material_dialog.take() else {
            return;
        };
        let libs = materials::libraries();
        let (title, entries, library) = match dialog.kind {
            MaterialKind::Appearance => (
                crate::labels::label("AppearanceCommand"),
                &libs.appearances,
                "Fusion Appearances",
            ),
            MaterialKind::Physical => (
                crate::labels::label("PhysicalMaterialCommand"),
                &libs.materials,
                "Fusion Material Library",
            ),
        };
        let used = self.in_this_design(dialog.kind);
        let mut picked: Option<String> = None;
        let mut close = false;
        egui::Window::new(egui::RichText::new(title.to_uppercase()).size(11.0))
            .id(egui::Id::unique("material-dialog"))
            .collapsible(false)
            .resizable(true)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .default_height((canvas.height() - 16.0).max(200.0))
            .show(ctx, |ui| {
                if dialog.kind == MaterialKind::Appearance {
                    ui.horizontal(|ui| {
                        ui.label("Apply To:");
                        ui.radio_value(&mut dialog.faces, false, "Bodies/Components");
                        ui.radio_value(&mut dialog.faces, true, "Faces");
                    });
                    ui.separator();
                }
                egui::CollapsingHeader::new("In This Design")
                    .default_open(true)
                    .show(ui, |ui| {
                        for name in &used {
                            let entry = match dialog.kind {
                                MaterialKind::Physical => libs.material(name),
                                MaterialKind::Appearance => libs.appearance(name),
                            }
                            .cloned()
                            .unwrap_or_else(|| Entry {
                                id: String::new(),
                                name: name.clone(),
                                category: String::new(),
                                color: [0.6, 0.6, 0.6],
                                appearance: None,
                            });
                            if swatch(ui, &entry, false) {
                                picked = Some(entry.name.clone());
                            }
                        }
                    });
                egui::CollapsingHeader::new("Library")
                    .default_open(true)
                    .show(ui, |ui| {
                        ui.label(egui::RichText::new(library).strong());
                        ui.horizontal(|ui| {
                            ui.label("Search");
                            ui.text_edit_singleline(&mut dialog.search);
                        });
                        let needle = dialog.search.to_lowercase();
                        egui::ScrollArea::vertical()
                            .max_height((canvas.height() - 260.0).max(120.0))
                            .show(ui, |ui| {
                                for category in materials::categories(entries) {
                                    let members: Vec<&Entry> = entries
                                        .iter()
                                        .filter(|e| e.category == category)
                                        .filter(|e| {
                                            needle.is_empty()
                                                || e.name.to_lowercase().contains(&needle)
                                        })
                                        .collect();
                                    if members.is_empty() {
                                        continue;
                                    }
                                    egui::CollapsingHeader::new(category)
                                        .default_open(!needle.is_empty())
                                        .show(ui, |ui| {
                                            for e in members {
                                                if swatch(ui, e, false) {
                                                    picked = Some(e.name.clone());
                                                }
                                            }
                                        });
                                }
                            });
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    close |= ui.button("Close").clicked();
                });
            });
        if let Some(name) = picked {
            if dialog.faces {
                // The design model holds appearances of components and bodies only.
                self.status = "Appearances can't be assigned to single faces yet".to_owned();
            } else {
                self.assign(dialog.kind, &name);
            }
        }
        if close || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            return;
        }
        self.material_dialog = Some(dialog);
    }
}
