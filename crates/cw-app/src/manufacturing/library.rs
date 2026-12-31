//! The Process Material Library dialog: the document's materials and their packagings in a
//! tree, with the selected one's values beside it.
use cw_cam::nesting::library::{
    CATEGORIES, LEAST_COST, LibraryMaterial, MATERIAL_TYPES, MaterialLibrary,
};
use cw_cam::nesting::model::{
    DocumentPackaging, MaterialNesting, NestMaterial, NestingAsset, PackagingForm,
};
use eframe::egui;

/// Process Material Library.
pub(super) const LIBRARY: &str = "MSF.MAGMatLibraryCmd.FusionNesting";

/// The largest length a field takes (mm).
const MOST: f64 = 1_000_000.0;

/// What the tree has selected.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Item {
    /// Every material and packaging.
    #[default]
    All,
    /// A material, by its place.
    Material(usize),
    /// A packaging, by its material's place and its own.
    Packaging(usize, usize),
}

/// What Copy took.
#[derive(Clone, Debug)]
enum Copied {
    Material(Box<LibraryMaterial>),
    Packaging(Box<DocumentPackaging>),
}

/// The page shown of a material.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Page {
    #[default]
    Material,
    Packaging,
    Nesting,
}

/// A command of the tree's right-click menu.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Command {
    Add,
    Copy,
    Paste,
    Duplicate,
    Rename,
    UpdateId,
    Delete,
    SetDefault,
}

/// The Process Material Library dialog.
#[derive(Debug)]
pub(super) struct LibraryDialog {
    library: MaterialLibrary,
    selected: Item,
    page: Page,
    copied: Option<Copied>,
    /// The item being renamed and its name as typed.
    renaming: Option<(Item, String)>,
}

fn length(ui: &mut egui::Ui, label: &str, value: &mut f64) -> bool {
    ui.label(label);
    let field = egui::DragValue::new(value)
        .suffix(" mm")
        .range(0.0..=MOST)
        .speed(1.0);
    let changed = ui.add(field).changed();
    ui.end_row();
    changed
}

/// An angle stored in radians, shown in degrees.
fn angle(ui: &mut egui::Ui, label: &str, value: &mut f64) {
    ui.label(label);
    let mut degrees = value.to_degrees();
    let field = egui::DragValue::new(&mut degrees)
        .suffix("°")
        .range(0.0..=360.0);
    if ui.add(field).changed() {
        *value = degrees.to_radians();
    }
    ui.end_row();
}

fn text(ui: &mut egui::Ui, label: &str, value: &mut String) {
    ui.label(label);
    ui.text_edit_singleline(value);
    ui.end_row();
}

/// A text with choices beside it; whether it changed.
fn text_choice(
    ui: &mut egui::Ui,
    id: impl std::hash::Hash + std::fmt::Debug,
    value: &mut String,
    choices: &[String],
) -> bool {
    ui.horizontal(|ui| {
        let mut changed = ui
            .add(egui::TextEdit::singleline(value).desired_width(110.0))
            .changed();
        egui::ComboBox::from_id_salt(id)
            .selected_text("")
            .width(16.0)
            .show_ui(ui, |ui| {
                for c in choices {
                    changed |= ui.selectable_value(value, c.clone(), c).changed();
                }
            });
        changed
    })
    .inner
}

fn color(ui: &mut egui::Ui, material: &mut NestMaterial) {
    let mut c = material.details.color.unwrap_or_default();
    if ui.color_edit_button_srgb(&mut c).changed() {
        material.details.color = Some(c);
    }
}

/// `standard` and the values in use, each once.
fn choices<'a>(standard: &[&str], used: impl Iterator<Item = &'a String>) -> Vec<String> {
    let mut out: Vec<String> = standard.iter().map(|s| (*s).to_owned()).collect();
    for u in used {
        if !u.is_empty() && !out.contains(u) {
            out.push(u.clone());
        }
    }
    out
}

fn form(ui: &mut egui::Ui, id: impl std::hash::Hash + std::fmt::Debug, value: &mut PackagingForm) {
    let name = |f: PackagingForm| match f {
        PackagingForm::Rectangular => "Rectangular",
        PackagingForm::Roll => "Roll",
    };
    egui::ComboBox::from_id_salt(id)
        .selected_text(name(*value))
        .show_ui(ui, |ui| {
            for f in [PackagingForm::Rectangular, PackagingForm::Roll] {
                ui.selectable_value(value, f, name(f));
            }
        });
}

/// The packaging table's head after its first column.
fn packaging_head(ui: &mut egui::Ui) {
    for head in ["Name", "Length", "Width", "Form", "Cost", "Comment"] {
        ui.strong(head);
    }
    ui.end_row();
}

/// A packaging table's row after its first column.
fn packaging_row(ui: &mut egui::Ui, id: (usize, usize), p: &mut DocumentPackaging) {
    ui.add(egui::TextEdit::singleline(&mut p.name).desired_width(100.0));
    for v in [&mut p.length, &mut p.width] {
        ui.add(egui::DragValue::new(v).suffix(" mm").range(0.0..=MOST));
    }
    form(ui, ("nest packaging form", id), &mut p.details.form);
    ui.add(egui::DragValue::new(&mut p.cost).range(LEAST_COST..=999_999.99));
    ui.add(egui::TextEdit::singleline(&mut p.details.comment).desired_width(100.0));
    ui.end_row();
}

fn nesting_page(ui: &mut egui::Ui, n: &mut MaterialNesting) {
    egui::Grid::new("nest material nesting")
        .num_columns(2)
        .show(ui, |ui| {
            ui.strong("Positioning");
            ui.end_row();
            length(ui, "Frame width", &mut n.frame_width);
            length(ui, "Item separation", &mut n.item_separation);
            ui.strong("Material grain");
            ui.end_row();
            angle(ui, "Grain orientation angle", &mut n.grain_orientation);
            ui.label("Double sided");
            ui.checkbox(&mut n.double_sided, "");
            ui.end_row();
            ui.strong("Orientation adjustments");
            ui.end_row();
            for (label, on) in [
                ("Rotate 90 degree", &mut n.grain_90),
                ("Rotate 180 degree", &mut n.grain_180),
                ("Rotate 270 degree", &mut n.grain_270),
            ] {
                ui.label(label);
                ui.checkbox(on, "");
                ui.end_row();
            }
            angle(ui, "Deviation", &mut n.max_deviation);
            angle(ui, "Increment", &mut n.deviation_increment);
        });
}

fn packaging_page(ui: &mut egui::Ui, p: &mut DocumentPackaging) {
    ui.strong(&p.name);
    egui::Grid::new("nest packaging")
        .num_columns(2)
        .show(ui, |ui| {
            ui.label("Form");
            form(ui, "nest packaging form", &mut p.details.form);
            ui.end_row();
            length(ui, "Length", &mut p.length);
            length(ui, "Width", &mut p.width);
            ui.label("Cost");
            ui.add(egui::DragValue::new(&mut p.cost).range(LEAST_COST..=999_999.99))
                .on_hover_text("Cost of one sheet of this size.");
            ui.end_row();
            text(ui, "Comment", &mut p.details.comment);
            ui.strong("Nesting");
            ui.end_row();
            let d = &mut p.details;
            length(ui, "Left trim", &mut d.left_trim);
            length(ui, "Right trim", &mut d.right_trim);
            length(ui, "Top trim", &mut d.top_trim);
            length(ui, "Bottom trim", &mut d.bottom_trim);
        });
}

impl LibraryDialog {
    pub(super) fn new(asset: &NestingAsset) -> Self {
        Self {
            library: MaterialLibrary::new(asset),
            selected: Item::All,
            page: Page::Material,
            copied: None,
            renaming: None,
        }
    }

    /// Why OK cannot be pressed (`None`: it can).
    pub(super) fn invalid(&self) -> Option<String> {
        self.library.invalid()
    }

    /// Puts the library in the document; the status line it reports.
    pub(super) fn run(&self, asset: &mut NestingAsset) -> Result<String, String> {
        asset.set_library(&self.library)?;
        Ok(format!(
            "materials: {} · packagings: {}",
            asset.materials.len(),
            asset.packagings.len()
        ))
    }

    /// The menu of a tree item, with what can be used now.
    fn menu(&self, item: Item) -> Vec<(Command, &'static str, bool)> {
        use Command::{Add, Copy, Delete, Duplicate, Paste, Rename, SetDefault, UpdateId};
        let l = &self.library;
        match item {
            Item::All => vec![
                (Add, "Add", true),
                (
                    Paste,
                    "Paste",
                    matches!(self.copied, Some(Copied::Material(_))),
                ),
            ],
            Item::Material(m) => vec![
                (Add, "Add", true),
                (Copy, "Copy", true),
                (
                    Paste,
                    "Paste",
                    matches!(self.copied, Some(Copied::Packaging(_))),
                ),
                (Duplicate, "Duplicate", true),
                (Rename, "Rename", true),
                (
                    UpdateId,
                    "Auto ID Update",
                    l.materials[m].material.details.id_customized,
                ),
                (Delete, "Delete", l.material_deletable(m)),
            ],
            Item::Packaging(m, p) => vec![
                (SetDefault, "Set as Default Packaging", true),
                (Copy, "Copy", true),
                (Duplicate, "Duplicate", true),
                (Rename, "Rename", true),
                (Delete, "Delete", l.packaging_deletable(m, p)),
            ],
        }
    }

    fn command(&mut self, item: Item, command: Command) {
        let l = &mut self.library;
        match (command, item) {
            (Command::Add, Item::All) => self.selected = Item::Material(l.add_material()),
            (Command::Add, Item::Material(m) | Item::Packaging(m, _)) => {
                self.selected = Item::Packaging(m, l.add_packaging(m));
            }
            (Command::Copy, Item::Material(m)) => {
                self.copied = Some(Copied::Material(Box::new(l.materials[m].clone())));
            }
            (Command::Copy, Item::Packaging(m, p)) => {
                let packaging = l.materials[m].packagings[p].packaging.clone();
                self.copied = Some(Copied::Packaging(Box::new(packaging)));
            }
            (Command::Paste, _) => match (&self.copied, item) {
                (Some(Copied::Material(copied)), Item::All) => {
                    self.selected = Item::Material(l.copy_material(copied));
                }
                (Some(Copied::Packaging(copied)), Item::Material(m)) => {
                    self.selected = Item::Packaging(m, l.copy_packaging(copied, m));
                }
                _ => {}
            },
            (Command::Duplicate, Item::Material(m)) => {
                let original = l.materials[m].clone();
                self.selected = Item::Material(l.copy_material(&original));
            }
            (Command::Duplicate, Item::Packaging(m, p)) => {
                let original = l.materials[m].packagings[p].packaging.clone();
                self.selected = Item::Packaging(m, l.copy_packaging(&original, m));
            }
            (Command::Rename, _) => self.renaming = Some((item, self.name(item).to_owned())),
            (Command::UpdateId, Item::Material(m)) => {
                let material = &mut l.materials[m].material;
                material.details.id_customized = false;
                material.update_id();
            }
            (Command::Delete, Item::Material(m)) => {
                if l.delete_material(m) {
                    self.selected = Item::All;
                    self.renaming = None;
                }
            }
            (Command::Delete, Item::Packaging(m, p)) => {
                if l.delete_packaging(m, p) {
                    self.selected = Item::Material(m);
                    self.renaming = None;
                }
            }
            (Command::SetDefault, Item::Packaging(m, p)) => {
                let packaging = &mut l.materials[m].packagings[p].packaging;
                packaging.is_active = !packaging.is_active;
            }
            _ => {}
        }
    }

    fn name(&self, item: Item) -> &str {
        match item {
            Item::All => "Materials and packagings",
            Item::Material(m) => &self.library.materials[m].material.id,
            Item::Packaging(m, p) => &self.library.materials[m].packagings[p].packaging.name,
        }
    }

    /// Gives an item the name entered for it; an empty one is not taken. A material's name
    /// is its id, which then no longer follows the material.
    fn rename(&mut self, item: Item, name: &str) {
        if name.is_empty() {
            return;
        }
        match item {
            Item::All => {}
            Item::Material(m) => {
                let material = &mut self.library.materials[m].material;
                material.id = name.into();
                material.details.id_customized = true;
            }
            Item::Packaging(m, p) => {
                self.library.materials[m].packagings[p].packaging.name = name.into();
            }
        }
    }

    pub(super) fn show(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| {
                ui.set_width(210.0);
                self.show_tree(ui);
            });
            ui.separator();
            ui.vertical(|ui| match self.selected {
                Item::All => self.show_tables(ui),
                Item::Material(m) => self.show_material(ui, m),
                Item::Packaging(m, p) => {
                    packaging_page(ui, &mut self.library.materials[m].packagings[p].packaging);
                }
            });
        });
    }

    fn show_tree(&mut self, ui: &mut egui::Ui) {
        let mut items = vec![(0.0, Item::All)];
        for (m, material) in self.library.materials.iter().enumerate() {
            items.push((1.0, Item::Material(m)));
            items.extend((0..material.packagings.len()).map(|p| (2.0, Item::Packaging(m, p))));
        }
        let mut chosen = None;
        for (depth, item) in items {
            ui.horizontal(|ui| {
                ui.add_space(depth * 14.0);
                self.show_item(ui, item, &mut chosen);
            });
        }
        if let Some((item, command)) = chosen {
            self.command(item, command);
        }
    }

    fn show_item(&mut self, ui: &mut egui::Ui, item: Item, chosen: &mut Option<(Item, Command)>) {
        if let Some((_, name)) = self.renaming.as_mut().filter(|(i, _)| *i == item) {
            let field = ui.add(egui::TextEdit::singleline(name).desired_width(140.0));
            field.request_focus();
            if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                self.renaming = None;
            } else if ui.input(|i| i.key_pressed(egui::Key::Enter)) || field.clicked_elsewhere() {
                let name = std::mem::take(name);
                self.rename(item, &name);
                self.renaming = None;
            }
            return;
        }
        let mut label = egui::RichText::new(self.name(item));
        // a default packaging shows in bold
        if let Item::Packaging(m, p) = item
            && self.library.materials[m].packagings[p].packaging.is_active
        {
            label = label.strong();
        }
        let row = ui.selectable_label(self.selected == item, label);
        if row.clicked() || row.secondary_clicked() {
            self.selected = item;
        }
        row.context_menu(|ui| {
            for (command, text, enabled) in self.menu(item) {
                let clicked = if let (Command::SetDefault, Item::Packaging(m, p)) = (command, item)
                {
                    let mut on = self.library.materials[m].packagings[p].packaging.is_active;
                    ui.checkbox(&mut on, text).clicked()
                } else {
                    ui.add_enabled(enabled, egui::Button::new(text)).clicked()
                };
                if clicked {
                    *chosen = Some((item, command));
                    ui.close();
                }
            }
        });
    }

    fn types(&self) -> Vec<String> {
        let used = self
            .library
            .materials
            .iter()
            .map(|m| &m.material.material_type);
        choices(&MATERIAL_TYPES, used)
    }

    fn categories(&self) -> Vec<String> {
        let used = self
            .library
            .materials
            .iter()
            .map(|m| &m.material.details.category);
        choices(&CATEGORIES, used)
    }

    /// Every material and every packaging, as tables.
    fn show_tables(&mut self, ui: &mut egui::Ui) {
        let (types, categories) = (self.types(), self.categories());
        ui.strong("Materials");
        if ui
            .small_button("+")
            .on_hover_text("Adds a material to the list.")
            .clicked()
        {
            self.library.add_material();
        }
        egui::Grid::new("nest materials")
            .num_columns(7)
            .striped(true)
            .show(ui, |ui| {
                for head in [
                    "Material ID",
                    "Material",
                    "Thickness",
                    "Category",
                    "Density",
                    "Nesting Color",
                    "Comment",
                ] {
                    ui.strong(head);
                }
                ui.end_row();
                for (i, m) in self.library.materials.iter_mut().enumerate() {
                    let m = &mut m.material;
                    let id = egui::TextEdit::singleline(&mut m.id).desired_width(130.0);
                    if ui.add(id).changed() {
                        m.details.id_customized = true;
                    }
                    let mut changed =
                        text_choice(ui, ("nest type", i), &mut m.material_type, &types);
                    let thickness = egui::DragValue::new(&mut m.thickness)
                        .suffix(" mm")
                        .speed(0.1)
                        .range(0.0..=MOST);
                    changed |= ui.add(thickness).changed();
                    if changed {
                        m.update_id();
                    }
                    let category = &mut m.details.category;
                    text_choice(ui, ("nest category", i), category, &categories);
                    ui.add(egui::DragValue::new(&mut m.details.density).speed(0.01));
                    color(ui, m);
                    let comment = &mut m.details.comment;
                    ui.add(egui::TextEdit::singleline(comment).desired_width(100.0));
                    ui.end_row();
                }
            });
        ui.add_space(8.0);
        ui.strong("Packaging");
        egui::Grid::new("nest packagings")
            .num_columns(7)
            .striped(true)
            .show(ui, |ui| {
                ui.strong("Material");
                packaging_head(ui);
                for (i, m) in self.library.materials.iter_mut().enumerate() {
                    for (j, p) in m.packagings.iter_mut().enumerate() {
                        ui.label(&m.material.id);
                        packaging_row(ui, (i, j), &mut p.packaging);
                    }
                }
            });
    }

    fn show_material(&mut self, ui: &mut egui::Ui, m: usize) {
        ui.strong(&self.library.materials[m].material.id);
        ui.horizontal(|ui| {
            for (page, text) in [
                (Page::Material, "Material"),
                (Page::Packaging, "Packaging"),
                (Page::Nesting, "Nesting"),
            ] {
                ui.selectable_value(&mut self.page, page, text);
            }
        });
        ui.separator();
        match self.page {
            Page::Material => {
                let (types, categories) = (self.types(), self.categories());
                let material = &mut self.library.materials[m].material;
                egui::Grid::new("nest material")
                    .num_columns(2)
                    .show(ui, |ui| {
                        ui.label("Material");
                        let kind = &mut material.material_type;
                        let mut changed = text_choice(ui, "nest type", kind, &types);
                        ui.end_row();
                        changed |= length(ui, "Thickness", &mut material.thickness);
                        if changed {
                            material.update_id();
                        }
                        ui.label("Category");
                        let category = &mut material.details.category;
                        text_choice(ui, "nest category", category, &categories);
                        ui.end_row();
                        ui.label("Density");
                        ui.add(egui::DragValue::new(&mut material.details.density).speed(0.01));
                        ui.end_row();
                        ui.label("Color");
                        color(ui, material);
                        ui.end_row();
                        text(ui, "Comment", &mut material.details.comment);
                    });
            }
            Page::Packaging => {
                if ui
                    .small_button("+")
                    .on_hover_text("Adds packaging for this material.")
                    .clicked()
                {
                    self.library.add_packaging(m);
                }
                egui::Grid::new("nest material packagings")
                    .num_columns(6)
                    .striped(true)
                    .show(ui, |ui| {
                        packaging_head(ui);
                        let packagings = &mut self.library.materials[m].packagings;
                        for (j, p) in packagings.iter_mut().enumerate() {
                            packaging_row(ui, (m, j), &mut p.packaging);
                        }
                    });
            }
            Page::Nesting => {
                let nesting = &mut self.library.materials[m].material.nesting;
                nesting_page(ui, nesting.get_or_insert_with(Default::default));
            }
        }
    }
}

#[cfg(test)]
impl LibraryDialog {
    /// The draft, for a test to edit.
    pub(super) fn library_mut(&mut self) -> &mut MaterialLibrary {
        &mut self.library
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Draws one frame of the dialog.
    fn frame(ctx: &egui::Context, dialog: &mut LibraryDialog, events: Vec<egui::Event>) {
        let input = egui::RawInput {
            events,
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| dialog.show(ui));
        out.textures_delta.clear();
    }

    fn enabled(dialog: &LibraryDialog, item: Item) -> Vec<&'static str> {
        dialog
            .menu(item)
            .into_iter()
            .filter(|(_, _, on)| *on)
            .map(|(_, text, _)| text)
            .collect()
    }

    #[test]
    fn the_tree_s_commands_edit_the_library() {
        let mut dialog = LibraryDialog::new(&NestingAsset::default());
        assert_eq!(enabled(&dialog, Item::All), ["Add"]);
        dialog.command(Item::All, Command::Add);
        assert_eq!(dialog.selected, Item::Material(1));
        dialog.command(Item::Material(1), Command::Add);
        assert_eq!(dialog.selected, Item::Packaging(1, 1));
        let packaging = |d: &LibraryDialog, m: usize, p: usize| {
            d.library.materials[m].packagings[p].packaging.clone()
        };
        assert!(packaging(&dialog, 1, 0).is_active && !packaging(&dialog, 1, 1).is_active);
        dialog.command(Item::Packaging(1, 1), Command::SetDefault);
        assert!(packaging(&dialog, 1, 1).is_active);
        // a copied packaging is pasted on a material, a copied material on the root
        dialog.command(Item::Packaging(1, 1), Command::Copy);
        assert_eq!(enabled(&dialog, Item::All), ["Add"]);
        dialog.command(Item::Material(0), Command::Paste);
        assert_eq!(dialog.selected, Item::Packaging(0, 1));
        dialog.command(Item::Material(0), Command::Copy);
        assert_eq!(enabled(&dialog, Item::All), ["Add", "Paste"]);
        dialog.command(Item::All, Command::Paste);
        assert_eq!(dialog.name(Item::Material(2)), "Generic - 0.5mm (Copy)");
        // a renamed material's id stays until it is made to follow again
        assert!(!enabled(&dialog, Item::Material(1)).contains(&"Auto ID Update"));
        dialog.rename(Item::Material(1), "");
        assert_eq!(dialog.name(Item::Material(1)), "Material.2 - 0.5mm");
        dialog.rename(Item::Material(1), "Mine");
        assert_eq!(dialog.name(Item::Material(1)), "Mine");
        assert!(enabled(&dialog, Item::Material(1)).contains(&"Auto ID Update"));
        dialog.command(Item::Material(1), Command::UpdateId);
        assert_eq!(dialog.name(Item::Material(1)), "Material.2 - 0.5mm");
        dialog.command(Item::Packaging(1, 0), Command::Delete);
        assert_eq!(dialog.library.materials[1].packagings.len(), 1);
        dialog.command(Item::Material(1), Command::Delete);
        assert_eq!(dialog.library.materials.len(), 2);
        assert_eq!(dialog.selected, Item::All);
        let mut asset = NestingAsset::default();
        assert_eq!(dialog.invalid(), None);
        dialog.run(&mut asset).unwrap();
        assert_eq!(asset.materials.len(), 2);
    }

    #[test]
    fn every_page_draws_and_a_name_is_typed_in_the_tree() {
        let ctx = egui::Context::default();
        let mut dialog = LibraryDialog::new(&NestingAsset::default());
        let before = dialog.library.materials.clone();
        for item in [Item::All, Item::Material(0), Item::Packaging(0, 0)] {
            dialog.selected = item;
            for page in [Page::Material, Page::Packaging, Page::Nesting] {
                dialog.page = page;
                frame(&ctx, &mut dialog, vec![]);
                frame(&ctx, &mut dialog, vec![]);
            }
        }
        // looking changes nothing
        assert_eq!(dialog.library.materials, before);
        dialog.command(Item::Packaging(0, 0), Command::Rename);
        frame(&ctx, &mut dialog, vec![]);
        frame(&ctx, &mut dialog, vec![]);
        let key = |key: egui::Key, modifiers: egui::Modifiers| egui::Event::Key {
            key,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers,
        };
        let typed = vec![
            key(egui::Key::A, egui::Modifiers::COMMAND),
            egui::Event::Text("Large sheet".into()),
        ];
        frame(&ctx, &mut dialog, typed);
        let enter = vec![key(egui::Key::Enter, egui::Modifiers::NONE)];
        frame(&ctx, &mut dialog, enter);
        assert_eq!(dialog.name(Item::Packaging(0, 0)), "Large sheet");
        assert!(dialog.renaming.is_none());
    }
}
