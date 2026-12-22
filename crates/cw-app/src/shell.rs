//! The Linux desktop shell: one native window (Wayland or X11) holding the menu bar, the
//! workspace switcher with its tabs and panels, the browser, the viewport, the timeline bar
//! and the status line, all drawn from the application model.
//!
//! Commands from menus, toolbar buttons and shortcuts go through one router
//! ([`Shell::run_command`]): the application's own commands (new, open, save, export, close,
//! undo, redo, preferences, visual styles, cancel and commit, delete, workspace cycling) run
//! here; any other id runs through the command definitions when one is registered for it,
//! and otherwise reports that the command is not available.
//!
//! Prompts use the desktop's own dialogs (XDG portal): the save prompt of a modified document
//! offers Save, Don't Save and Cancel; a never-saved document asks for a file.

use std::collections::BTreeMap;
use std::path::PathBuf;

use eframe::egui;

use crate::app::{Application, NATIVE_WORKSPACES, UserFiles};
use crate::browser::{self, BrowserView, NodeKind};
use crate::camera::ViewOrientation;
use crate::documents::{DocId, Prompter, SaveChoice};
use crate::selection::Selection;
use crate::shortcuts::{self, KeyOutcome};
use crate::timeline::{self, Action};
use crate::viewport::{
    self, DEFAULT_VISUAL_STYLE, Modifiers, Primitive, Shape, Source, VISUAL_STYLES, ViewRect,
};

/// The commands the shell runs itself.
pub const SHELL_COMMANDS: [&str; 18] = [
    "NewDocumentCommand",
    "OpenCommand",
    "OpenDocumentCommand",
    "SaveDocumentCommand",
    "PLM360SaveCommand",
    "PLM360SaveAsCommand",
    "ExportCommand",
    "CloseCommand",
    "UndoCommand",
    "RedoCommand",
    "PreferencesCommand",
    "ViewVisualStyleCommand",
    "CancelCommand",
    "CommitCommand",
    "DeleteCommand",
    "FusionDeleteCommand",
    "CycleWorkspacesForwardCommand",
    "CycleWorkspacesBackwardCommand",
];

/// The text shown for an id: the id without its kind suffix, split into words
/// (`SolidCreatePanel` → "Solid Create").
#[must_use]
pub fn display_label(id: &str) -> String {
    let mut base = id;
    for suffix in [
        "CommandGroup",
        "Command",
        "CmdDef",
        "Cmd",
        "Panel",
        "Tab",
        "Environment",
    ] {
        if let Some(b) = base.strip_suffix(suffix)
            && !b.is_empty()
        {
            base = b;
            break;
        }
    }
    let mut out = String::new();
    let chars: Vec<char> = base.chars().collect();
    for (i, c) in chars.iter().enumerate() {
        if i > 0 && c.is_uppercase() {
            let prev = chars[i - 1];
            let next_lower = chars.get(i + 1).is_some_and(|n| n.is_lowercase());
            if prev.is_lowercase() || ((prev.is_uppercase() || prev.is_ascii_digit()) && next_lower)
            {
                out.push(' ');
            }
        }
        out.push(*c);
    }
    out
}

/// The key value of an egui key press (`KeyCodes` | `KeyboardModifiers`).
#[must_use]
pub fn key_value(key: egui::Key, mods: egui::Modifiers) -> Option<u32> {
    use egui::Key as K;
    let code = match key {
        K::Escape => shortcuts::KEY_ESCAPE,
        K::Tab => shortcuts::KEY_TAB,
        K::Backspace => shortcuts::KEY_BACKSPACE,
        K::Enter => shortcuts::KEY_RETURN,
        K::Delete => shortcuts::KEY_DELETE,
        K::Insert => 0x0100_0006,
        K::Home => 0x0100_0010,
        K::End => 0x0100_0011,
        K::ArrowLeft => 0x0100_0012,
        K::ArrowUp => 0x0100_0013,
        K::ArrowRight => 0x0100_0014,
        K::ArrowDown => 0x0100_0015,
        K::PageUp => 0x0100_0016,
        K::PageDown => 0x0100_0017,
        K::Space => 0x20,
        K::Comma => 0x2c,
        K::Minus => 0x2d,
        K::Period => 0x2e,
        K::Slash => 0x2f,
        K::Semicolon => 0x3b,
        K::Equals => 0x3d,
        K::OpenBracket => 0x5b,
        K::Backslash => 0x5c,
        K::CloseBracket => 0x5d,
        K::Backtick => 0x60,
        other => {
            let name = other.name();
            let mut chars = name.chars();
            match (chars.next(), chars.next()) {
                (Some(c), None) if c.is_ascii_alphanumeric() => u32::from(c.to_ascii_uppercase()),
                _ => {
                    let n: u32 = name.strip_prefix('F')?.parse().ok()?;
                    if !(1..=35).contains(&n) {
                        return None;
                    }
                    0x0100_0030 + n - 1
                }
            }
        }
    };
    let mut value = code;
    if mods.shift {
        value |= shortcuts::SHIFT;
    }
    if mods.ctrl || mods.command {
        value |= shortcuts::CTRL;
    }
    if mods.alt {
        value |= shortcuts::ALT;
    }
    Some(value)
}

/// The desktop dialogs as the documents' prompter.
#[derive(Debug, Default)]
pub struct DesktopPrompter;

impl Prompter for DesktopPrompter {
    fn save_changes(&mut self, name: &str) -> SaveChoice {
        let answer = rfd::MessageDialog::new()
            .set_level(rfd::MessageLevel::Warning)
            .set_title("caddywompus")
            .set_description(format!("Save the changes to {name} before closing?"))
            .set_buttons(rfd::MessageButtons::YesNoCancelCustom(
                "Save".to_owned(),
                "Don't Save".to_owned(),
                "Cancel".to_owned(),
            ))
            .show();
        match answer {
            rfd::MessageDialogResult::Custom(t) if t == "Save" => SaveChoice::Save,
            rfd::MessageDialogResult::Yes => SaveChoice::Save,
            rfd::MessageDialogResult::Custom(t) if t == "Don't Save" => SaveChoice::DontSave,
            rfd::MessageDialogResult::No => SaveChoice::DontSave,
            _ => SaveChoice::Cancel,
        }
    }

    fn save_path(&mut self, suggested_name: &str) -> Option<PathBuf> {
        rfd::FileDialog::new()
            .set_title("Save")
            .add_filter("caddywompus design", &["c3d"])
            .set_file_name(format!("{suggested_name}.c3d"))
            .save_file()
            .map(|p| {
                if p.extension().is_none() {
                    p.with_extension("c3d")
                } else {
                    p
                }
            })
    }
}

/// A drag in the viewport.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Drag {
    /// A selection window from this screen point.
    Window([f64; 2]),
}

/// The window's state.
pub struct Shell {
    /// The application model.
    pub app: Application,
    browsers: BTreeMap<DocId, BrowserView>,
    tab: BTreeMap<String, String>,
    status: String,
    visual_style: i32,
    show_preferences: bool,
    drag: Option<Drag>,
    rect: ViewRect,
    renaming: Option<(cw_design::EntryKey, String)>,
}

impl std::fmt::Debug for Shell {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Shell")
            .field("status", &self.status)
            .finish_non_exhaustive()
    }
}

/// Opens the application window and runs until it closes.
///
/// # Errors
/// The window system's failure to open a window.
pub fn run() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("caddywompus")
            .with_app_id("caddywompus")
            .with_inner_size([1400.0, 900.0]),
        ..Default::default()
    };
    eframe::run_native(
        "caddywompus",
        options,
        Box::new(|_cc| {
            Ok(Box::new(Shell::new(Application::start(
                UserFiles::for_user(),
            ))))
        }),
    )
}

impl Shell {
    /// A shell over an application.
    #[must_use]
    pub fn new(app: Application) -> Self {
        Self {
            app,
            browsers: BTreeMap::new(),
            tab: BTreeMap::new(),
            status: String::new(),
            visual_style: DEFAULT_VISUAL_STYLE,
            show_preferences: false,
            drag: None,
            rect: ViewRect {
                width: 1.0,
                height: 1.0,
            },
            renaming: None,
        }
    }

    /// The status line.
    #[must_use]
    pub fn status(&self) -> &str {
        &self.status
    }

    /// The visual style in use (`VisualStyles`).
    #[must_use]
    pub const fn visual_style(&self) -> i32 {
        self.visual_style
    }

    /// Whether a command id can run now.
    #[must_use]
    pub fn is_available(&self, id: &str) -> bool {
        SHELL_COMMANDS.contains(&id) || self.app.definitions.contains(id)
    }

    fn report<T>(&mut self, what: &str, r: crate::error::AppResult<T>) -> Option<T> {
        match r {
            Ok(v) => Some(v),
            Err(e) => {
                self.status = format!("{what}: {}", e.message());
                None
            }
        }
    }

    /// Runs a command by id with its argument, using `prompter` for questions.
    pub fn run_command(&mut self, id: &str, argument: &str, prompter: &mut dyn Prompter) {
        self.status.clear();
        match id {
            "NewDocumentCommand" => {
                self.app.new_design();
            }
            "OpenCommand" | "OpenDocumentCommand" => {
                if let Some(path) = rfd::FileDialog::new()
                    .set_title("Open")
                    .add_filter("Designs", &["c3d", "f3d"])
                    .pick_file()
                {
                    self.open(&path);
                }
            }
            "SaveDocumentCommand" | "PLM360SaveCommand" => {
                if let Some(doc) = self.app.documents.active_id() {
                    let r = self.app.save(doc, "", prompter);
                    self.report("Save", r);
                }
            }
            "PLM360SaveAsCommand" => {
                if let Some(doc) = self.app.documents.active_id() {
                    let name = self
                        .app
                        .documents
                        .get(doc)
                        .map(|d| d.name().to_owned())
                        .unwrap_or_default();
                    if let Some(path) = prompter.save_path(&name) {
                        let r = self.app.save_as(doc, &path, "");
                        self.report("Save As", r);
                    }
                }
            }
            "ExportCommand" => {
                if let Some(doc) = self.app.documents.active_id() {
                    let name = self
                        .app
                        .documents
                        .get(doc)
                        .map(|d| d.name().to_owned())
                        .unwrap_or_default();
                    if let Some(path) = rfd::FileDialog::new()
                        .set_title("Export")
                        .add_filter("Fusion archive", &["f3d"])
                        .set_file_name(format!("{name}.f3d"))
                        .save_file()
                    {
                        let path = path.with_extension("f3d");
                        let r = self.app.save_as(doc, &path, "");
                        if self.report("Export", r).is_some() {
                            self.status = format!("Exported {}", path.display());
                        }
                    }
                }
            }
            "CloseCommand" => {
                if let Some(doc) = self.app.documents.active_id() {
                    let r = self.app.close(doc, prompter);
                    self.report("Close", r);
                }
            }
            "UndoCommand" => {
                let r = self.app.undo();
                if self.report("Undo", r) == Some(false) {
                    self.status = "Nothing to undo".to_owned();
                }
            }
            "RedoCommand" => {
                let r = self.app.redo();
                if self.report("Redo", r) == Some(false) {
                    self.status = "Nothing to redo".to_owned();
                }
            }
            "PreferencesCommand" => self.show_preferences = true,
            "ViewVisualStyleCommand" => {
                if let Some(i) = VISUAL_STYLES.iter().position(|s| *s == argument) {
                    self.visual_style = i32::try_from(i).unwrap_or(DEFAULT_VISUAL_STYLE);
                }
            }
            "CancelCommand" => self.cancel(),
            "CommitCommand" => {
                if let Some(doc) = self.app.documents.active_mut() {
                    self.app.commands.ok(doc);
                }
            }
            "DeleteCommand" | "FusionDeleteCommand" => self.delete_selected(),
            "CycleWorkspacesForwardCommand" | "CycleWorkspacesBackwardCommand" => {
                let forward = id == "CycleWorkspacesForwardCommand";
                self.cycle_workspace(forward);
            }
            other => {
                if self.app.definitions.contains(other) {
                    if let Some(doc) = self.app.documents.active_mut() {
                        let r = self
                            .app
                            .commands
                            .start(&mut self.app.definitions, other, doc);
                        if let Err(e) = r {
                            self.status = format!("{}: {}", display_label(other), e.message());
                        }
                    }
                } else {
                    self.status = format!("{} is not available yet", display_label(other));
                }
            }
        }
    }

    fn open(&mut self, path: &std::path::Path) {
        let r = self.app.open(path);
        self.report("Open", r);
    }

    fn cancel(&mut self) {
        let running = !self.app.commands.active_command().is_empty()
            && self.app.commands.active_command() != crate::commands::SELECT_COMMAND_ID;
        if let Some(doc) = self.app.documents.active_mut() {
            if running {
                self.app.commands.cancel(doc);
            } else {
                doc.selection.clear();
            }
        }
    }

    fn cycle_workspace(&mut self, forward: bool) {
        let ids: Vec<&str> = NATIVE_WORKSPACES.iter().map(|w| w.0).collect();
        let current = self
            .app
            .layout
            .active_workspace()
            .unwrap_or(ids[0])
            .to_owned();
        let at = ids.iter().position(|w| *w == current).unwrap_or(0);
        let next = if forward {
            (at + 1) % ids.len()
        } else {
            (at + ids.len() - 1) % ids.len()
        };
        let r = self.app.activate_workspace(ids[next]);
        self.report("Workspace", r);
    }

    /// Deletes what is selected: construction entities and timeline items.
    fn delete_selected(&mut self) {
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let picked: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        if picked.is_empty() {
            self.status = "Nothing is selected".to_owned();
            return;
        }
        let prims = viewport::construction_scene(doc.design());
        let mut failures = Vec::new();
        for id in &picked {
            if let Some(Source::Construction(k)) = prims
                .iter()
                .find(|p| p.entity.as_ref().is_some_and(|e| e.id() == id))
                .map(|p| p.source.clone())
            {
                if let Err(e) = doc.design_mut().delete_construction(&k) {
                    failures.push(e.message().to_owned());
                }
            } else if let Some(key) = timeline::bar(doc.design())
                .items
                .iter()
                .find(|i| timeline_entity_id(i.key) == *id)
                .map(|i| i.key)
                && let Err(e) = timeline::apply(doc.design_mut(), &Action::Delete(key))
            {
                failures.push(e.message().to_owned());
            }
        }
        doc.selection.clear();
        if !failures.is_empty() {
            self.status = format!("Delete: {}", failures.join("; "));
        }
    }

    fn handle_keys(&mut self, ctx: &egui::Context) {
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        let events = ctx.input(|i| i.events.clone());
        for e in events {
            let egui::Event::Key {
                key,
                pressed: true,
                repeat,
                modifiers,
                ..
            } = e
            else {
                continue;
            };
            let Some(value) = key_value(key, modifiers) else {
                continue;
            };
            let active = self
                .app
                .commands
                .command()
                .map(|_| (self.app.commands.active_command().to_owned(), true));
            let outcome = self.app.hotkeys.key_press(
                value,
                repeat,
                &|c| self.is_available(c),
                active.as_ref().map(|(c, i)| (c.as_str(), *i)),
            );
            if let KeyOutcome::Run(cmd, arg) = outcome {
                self.run_command(&cmd, &arg, &mut DesktopPrompter);
            }
        }
    }

    fn menu_bar(&mut self, ui: &mut egui::Ui) {
        let mut run: Option<(&'static str, String)> = None;
        let mut open_recent: Option<PathBuf> = None;
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("File", |ui| {
                for (label, id) in [
                    ("New Design", "NewDocumentCommand"),
                    ("Open…", "OpenCommand"),
                    ("Save", "SaveDocumentCommand"),
                    ("Save As…", "PLM360SaveAsCommand"),
                    ("Export…", "ExportCommand"),
                    ("Close", "CloseCommand"),
                ] {
                    if ui.button(label).clicked() {
                        run = Some((id, String::new()));
                    }
                }
                ui.menu_button("Open Recent", |ui| {
                    let shown = self.app.recent_shown();
                    if shown.is_empty() {
                        ui.label("No recent designs");
                    }
                    for e in shown {
                        let text = if e.pinned {
                            format!("📌 {}", e.display_name)
                        } else {
                            e.display_name.clone()
                        };
                        if ui
                            .button(text)
                            .on_hover_text(e.path.display().to_string())
                            .clicked()
                        {
                            open_recent = Some(e.path.clone());
                        }
                    }
                    ui.separator();
                    if ui.button("Clear Recent").clicked() {
                        self.app.recent.clear();
                    }
                });
                ui.separator();
                if ui.button("Preferences…").clicked() {
                    run = Some(("PreferencesCommand", String::new()));
                }
                if ui.button("Quit").clicked() {
                    ui.send_viewport_cmd(egui::ViewportCommand::Close);
                }
            });
            ui.menu_button("Edit", |ui| {
                let doc = self.app.documents.active();
                let undo = doc
                    .and_then(|d| d.undo_label())
                    .map_or_else(|| "Undo".to_owned(), |l| format!("Undo {l}"));
                let redo = doc
                    .and_then(|d| d.redo_label())
                    .map_or_else(|| "Redo".to_owned(), |l| format!("Redo {l}"));
                if ui.button(undo).clicked() {
                    run = Some(("UndoCommand", String::new()));
                }
                if ui.button(redo).clicked() {
                    run = Some(("RedoCommand", String::new()));
                }
                ui.separator();
                if ui.button("Delete").clicked() {
                    run = Some(("FusionDeleteCommand", String::new()));
                }
            });
            ui.menu_button("View", |ui| {
                for (label, v) in [
                    ("Home", None),
                    ("Front", Some(ViewOrientation::Front)),
                    ("Back", Some(ViewOrientation::Back)),
                    ("Top", Some(ViewOrientation::Top)),
                    ("Bottom", Some(ViewOrientation::Bottom)),
                    ("Left", Some(ViewOrientation::Left)),
                    ("Right", Some(ViewOrientation::Right)),
                    ("Top Right Iso", Some(ViewOrientation::IsoTopRight)),
                ] {
                    if ui.button(label).clicked()
                        && let Some(doc) = self.app.documents.active_mut()
                    {
                        match v {
                            Some(v) => {
                                let scene = doc.scene;
                                doc.camera.set_view_orientation(v, &scene);
                            }
                            None => doc.camera = doc.home,
                        }
                    }
                }
                ui.separator();
                ui.menu_button("Visual Style", |ui| {
                    for (i, s) in VISUAL_STYLES.iter().enumerate() {
                        let current = usize::try_from(self.visual_style).ok() == Some(i);
                        if ui
                            .radio(current, display_label(s.trim_end_matches("VisualStyle")))
                            .clicked()
                        {
                            run = Some(("ViewVisualStyleCommand", (*s).to_owned()));
                        }
                    }
                });
            });
        });
        if let Some(path) = open_recent {
            self.open(&path);
        }
        if let Some((id, arg)) = run {
            self.run_command(id, &arg, &mut DesktopPrompter);
        }
    }

    fn toolbar(&mut self, ui: &mut egui::Ui) {
        let active_ws = self
            .app
            .layout
            .active_workspace()
            .unwrap_or_default()
            .to_owned();
        let mode = self
            .app
            .documents
            .active()
            .map_or("", |d| design_mode(d.design()))
            .to_owned();
        let mut switch_to: Option<&str> = None;
        let mut run: Option<String> = None;
        ui.horizontal(|ui| {
            let current = NATIVE_WORKSPACES
                .iter()
                .find(|w| w.0 == active_ws)
                .map_or("", |w| w.1);
            egui::ComboBox::from_id_salt("workspace")
                .selected_text(current.to_uppercase())
                .show_ui(ui, |ui| {
                    for (id, name, _, _) in NATIVE_WORKSPACES {
                        if ui.selectable_label(id == active_ws, name).clicked() {
                            switch_to = Some(id);
                        }
                    }
                });
            let tabs: Vec<String> = self
                .app
                .layout
                .shown_tabs(&active_ws, Some(&active_ws), &mode, &|_| false)
                .into_iter()
                .map(|t| t.id.clone())
                .collect();
            let selected = self
                .tab
                .get(&active_ws)
                .filter(|t| tabs.contains(t))
                .cloned()
                .or_else(|| tabs.first().cloned());
            for t in &tabs {
                let label = display_label(t).to_uppercase();
                if ui
                    .selectable_label(selected.as_deref() == Some(t), label)
                    .clicked()
                {
                    self.tab.insert(active_ws.clone(), t.clone());
                }
            }
            if let Some(sel) = selected {
                self.tab.insert(active_ws.clone(), sel);
            }
        });
        let selected = self.tab.get(&active_ws).cloned();
        if let Some(tab) = selected.and_then(|t| self.app.layout.tab(&active_ws, &t).cloned()) {
            ui.horizontal_wrapped(|ui| {
                for panel_id in &tab.panels {
                    let Some(panel) = self.app.layout.panel(&tab.asset, panel_id) else {
                        continue;
                    };
                    let ids = panel.controls.command_ids();
                    if ids.is_empty() {
                        continue;
                    }
                    ui.group(|ui| {
                        ui.vertical(|ui| {
                            ui.horizontal(|ui| {
                                for id in panel.promoted.iter().filter(|p| !p.is_empty()) {
                                    if ui.small_button(display_label(id)).clicked() {
                                        run = Some(id.clone());
                                    }
                                }
                            });
                            ui.menu_button(
                                format!("{} ▾", display_label(panel_id).to_uppercase()),
                                |ui| {
                                    for id in &ids {
                                        if ui.button(display_label(id)).clicked() {
                                            run = Some(id.clone());
                                        }
                                    }
                                },
                            );
                        });
                    });
                }
            });
        }
        if let Some(ws) = switch_to {
            let r = self.app.activate_workspace(ws);
            self.report("Workspace", r);
        }
        if let Some(id) = run {
            self.run_command(&id, "", &mut DesktopPrompter);
        }
    }

    fn browser_panel(&mut self, ui: &mut egui::Ui) {
        let Some(doc_id) = self.app.documents.active_id() else {
            return;
        };
        let Some(doc) = self.app.documents.get(doc_id) else {
            return;
        };
        let units = doc.design().unit_context().length.to_string();
        let tree = browser::build(doc.design(), doc.name(), &units, &[]);
        let view = self.browsers.entry(doc_id).or_default();
        let rows: Vec<(usize, browser::Node, bool)> = view
            .rows(&tree)
            .into_iter()
            .map(|r| (r.depth, r.node.clone(), r.expanded))
            .collect();
        let selected: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let prims = viewport::construction_scene(doc.design());
        let mut toggle: Option<String> = None;
        let mut bulb: Option<(NodeKind, bool)> = None;
        let mut pick: Option<Selection> = None;
        let mods = ui.input(|i| i.modifiers);
        egui::ScrollArea::vertical().show(ui, |ui| {
            for (depth, node, expanded) in rows {
                ui.horizontal(|ui| {
                    ui.add_space(14.0 * f32::from(u8::try_from(depth).unwrap_or(u8::MAX)));
                    if node.children.is_empty() {
                        ui.add_space(18.0);
                    } else if ui.small_button(if expanded { "▾" } else { "▸" }).clicked() {
                        toggle = Some(node.key.clone());
                    }
                    if let Some(on) = node.bulb {
                        let mut v = on;
                        if ui
                            .checkbox(&mut v, "")
                            .on_hover_text("Visibility")
                            .changed()
                        {
                            bulb = Some((node.kind.clone(), v));
                        }
                    }
                    let entity = node_entity(&node.kind, &prims);
                    let is_sel = entity
                        .as_ref()
                        .is_some_and(|e| selected.iter().any(|s| s == e.id()));
                    if ui.selectable_label(is_sel, &node.label).clicked()
                        && let Some(e) = entity
                    {
                        pick = Some(Selection::new(e, None));
                    }
                });
            }
        });
        if let Some(k) = toggle
            && let Some(v) = self.browsers.get_mut(&doc_id)
        {
            v.toggle(&k);
        }
        if let Some((kind, on)) = bulb
            && let Some(d) = self.app.documents.get_mut(doc_id)
        {
            let r = browser::set_bulb(d.design_mut(), &kind, on);
            self.report("Visibility", r);
        }
        if let Some(s) = pick
            && let Some(d) = self.app.documents.get_mut(doc_id)
        {
            viewport::click(
                &mut d.selection,
                Some(s),
                Modifiers {
                    shift: mods.shift,
                    ctrl: mods.ctrl || mods.command,
                },
            );
        }
    }

    fn timeline_panel(&mut self, ui: &mut egui::Ui) {
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let bar = timeline::bar(doc.design());
        let mut action: Option<Action> = None;
        let selected: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let mut pick: Option<(Selection, Modifiers)> = None;
        let mut edit: Option<String> = None;
        ui.horizontal(|ui| {
            if ui
                .small_button("⏮")
                .on_hover_text("Move to beginning")
                .clicked()
            {
                action = Some(Action::ToBeginning);
            }
            if ui.small_button("◀").on_hover_text("Step back").clicked() {
                action = Some(Action::StepBack);
            }
            if ui.small_button("▶").on_hover_text("Step forward").clicked() {
                action = Some(Action::StepForward);
            }
            if ui.small_button("⏭").on_hover_text("Move to end").clicked() {
                action = Some(Action::ToEnd);
            }
            ui.separator();
            if bar.items.is_empty() {
                ui.label("No timeline");
            }
            for (i, item) in bar.items.iter().enumerate() {
                if i == bar.marker {
                    ui.label("┃");
                }
                let id = timeline_entity_id(item.key);
                let mut text = egui::RichText::new(if item.is_group {
                    format!("[{}]", item.name)
                } else {
                    item.name.clone()
                });
                if item.is_rolled_back || item.is_suppressed {
                    text = text.weak();
                }
                if item.is_suppressed {
                    text = text.strikethrough();
                }
                let r = ui.selectable_label(selected.contains(&id), text);
                let r = if item.message.is_empty() {
                    r
                } else {
                    r.on_hover_text(&item.message)
                };
                if r.double_clicked() {
                    edit = Some(item.name.clone());
                } else if r.clicked() {
                    let m = ui.input(|i| i.modifiers);
                    pick = Some((
                        Selection::new(
                            crate::selection::EntityRef::new("Features", id.clone()),
                            None,
                        ),
                        Modifiers {
                            shift: m.shift,
                            ctrl: m.ctrl || m.command,
                        },
                    ));
                }
                r.context_menu(|ui| {
                    if ui.button("Roll Timeline Here").clicked() {
                        action = Some(Action::RollTo(item.key, false));
                    }
                    let s = if item.is_suppressed {
                        "Unsuppress"
                    } else {
                        "Suppress"
                    };
                    if ui.button(s).clicked() {
                        action = Some(Action::Suppress(item.key, !item.is_suppressed));
                    }
                    if item.is_group {
                        if ui
                            .button(if item.is_collapsed {
                                "Expand Group"
                            } else {
                                "Collapse Group"
                            })
                            .clicked()
                        {
                            action = Some(Action::Collapse(item.key, !item.is_collapsed));
                        }
                        if item.is_collapsed && ui.button("Ungroup").clicked() {
                            action = Some(Action::Ungroup(item.key));
                        }
                    }
                    if ui.button("Rename").clicked() {
                        self.renaming = Some((item.key, item.name.clone()));
                    }
                    if ui.button("Delete").clicked() {
                        action = Some(Action::Delete(item.key));
                    }
                });
            }
            if bar.marker == bar.items.len() && !bar.items.is_empty() {
                ui.label("┃");
            }
        });
        if let Some((key, mut name)) = self.renaming.take() {
            let mut done = false;
            let mut keep = true;
            ui.horizontal(|ui| {
                ui.label("Name:");
                let r = ui.text_edit_singleline(&mut name);
                if r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                    done = true;
                }
                if ui.button("OK").clicked() {
                    done = true;
                }
                if ui.button("Cancel").clicked() {
                    keep = false;
                }
            });
            if done {
                action = Some(Action::Rename(key, name));
            } else if keep {
                self.renaming = Some((key, name));
            }
        }
        if let Some((s, m)) = pick {
            viewport::click(&mut doc.selection, Some(s), m);
        }
        if let Some(a) = action {
            let r = timeline::apply(doc.design_mut(), &a);
            self.report("Timeline", r);
        }
        if let Some(name) = edit {
            self.status = format!("Editing {name} is not available yet");
        }
    }

    fn viewport_panel(&mut self, ui: &mut egui::Ui) {
        let size = ui.available_size();
        let (response, painter) = ui.allocate_painter(size, egui::Sense::click_and_drag());
        let origin = response.rect.min;
        self.rect = ViewRect {
            width: f64::from(response.rect.width()),
            height: f64::from(response.rect.height()),
        };
        let rect = self.rect;
        let dark = ui.visuals().dark_mode;
        painter.rect_filled(
            response.rect,
            0.0,
            if dark {
                egui::Color32::from_gray(38)
            } else {
                egui::Color32::from_gray(235)
            },
        );
        let prefs_reversed = self.app.preferences.general.is_zoom_direction_reversed;
        let constrained = self.app.preferences.general.default_orbit() == 0;
        let touchpad = self.app.preferences.general.is_touchpad_used_for_gestures;
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let local = |p: egui::Pos2| [f64::from(p.x - origin.x), f64::from(p.y - origin.y)];
        let mods = ui.input(|i| i.modifiers);
        let ctrl = mods.ctrl || mods.command;
        // Navigation.
        if response.dragged_by(egui::PointerButton::Middle) {
            let d = response.drag_delta();
            let (dx, dy) = (f64::from(d.x), f64::from(d.y));
            if mods.shift && ctrl {
                let f = 1.0 + dy * 0.005;
                let c = [rect.width / 2.0, rect.height / 2.0];
                viewport::zoom_at(&mut doc.camera, rect, f, c);
            } else if mods.shift {
                let scene = doc.scene;
                viewport::orbit(&mut doc.camera, &scene, dx, dy, constrained);
            } else {
                viewport::pan(&mut doc.camera, rect, dx, dy);
            }
        }
        if response.double_clicked_by(egui::PointerButton::Middle) {
            let scene = doc.scene;
            let mut c = doc.camera;
            c.fit_box(
                cw_math::Point3::new(-5.0, -5.0, -5.0),
                cw_math::Point3::new(5.0, 5.0, 5.0),
                rect.aspect(),
            );
            let _ = scene;
            doc.camera = c;
        }
        if let Some(hover) = response.hover_pos() {
            let wheel: Vec<(egui::MouseWheelUnit, egui::Vec2)> = ui.input(|i| {
                i.events
                    .iter()
                    .filter_map(|e| match e {
                        egui::Event::MouseWheel { unit, delta, .. } => Some((*unit, *delta)),
                        _ => None,
                    })
                    .collect()
            });
            for (unit, d) in wheel {
                if touchpad {
                    let (dx, dy) = (f64::from(d.x), f64::from(d.y));
                    if ctrl {
                        viewport::zoom_at(
                            &mut doc.camera,
                            rect,
                            viewport::wheel_factor(wheel_eighths(unit, d.y), prefs_reversed),
                            local(hover),
                        );
                    } else if mods.shift {
                        let scene = doc.scene;
                        viewport::orbit(&mut doc.camera, &scene, dx, dy, constrained);
                    } else {
                        viewport::pan(&mut doc.camera, rect, dx, dy);
                    }
                } else {
                    viewport::zoom_at(
                        &mut doc.camera,
                        rect,
                        viewport::wheel_factor(wheel_eighths(unit, d.y), prefs_reversed),
                        local(hover),
                    );
                }
            }
        }
        // The scene.
        let camera = doc.camera;
        let mut prims: Vec<Primitive> = viewport::grid(&doc.scene, 1.0, 10);
        prims.extend(viewport::construction_scene(doc.design()));
        // Selection.
        if response.clicked_by(egui::PointerButton::Primary)
            && let Some(p) = response.interact_pointer_pos()
        {
            let hit = viewport::pick(&prims, &camera, rect, local(p))
                .and_then(|h| h.entity.clone())
                .map(|e| Selection::new(e, None));
            viewport::click(
                &mut doc.selection,
                hit,
                Modifiers {
                    shift: mods.shift,
                    ctrl,
                },
            );
        }
        if response.drag_started_by(egui::PointerButton::Primary)
            && let Some(p) = response.interact_pointer_pos()
        {
            self.drag = Some(Drag::Window(local(p)));
        }
        if let Some(Drag::Window(a)) = self.drag {
            if let Some(p) = response
                .interact_pointer_pos()
                .or_else(|| response.hover_pos())
            {
                let b = local(p);
                let to = |q: [f64; 2]| egui::pos2(origin.x + q[0] as f32, origin.y + q[1] as f32);
                let crossing = b[0] < a[0];
                let color = if crossing {
                    egui::Color32::from_rgb(80, 180, 80)
                } else {
                    egui::Color32::from_rgb(80, 120, 220)
                };
                painter.rect_stroke(
                    egui::Rect::from_two_pos(to(a), to(b)),
                    0.0,
                    egui::Stroke::new(1.0, color),
                    egui::StrokeKind::Middle,
                );
                if response.drag_stopped() {
                    let hits = viewport::window(&prims, &camera, rect, a, b)
                        .into_iter()
                        .filter_map(|h| h.entity.clone())
                        .map(|e| Selection::new(e, None))
                        .collect();
                    viewport::window_select(
                        &mut doc.selection,
                        hits,
                        Modifiers {
                            shift: mods.shift,
                            ctrl,
                        },
                    );
                    self.drag = None;
                }
            } else {
                self.drag = None;
            }
        }
        let selected: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let hovered = response
            .hover_pos()
            .and_then(|p| viewport::pick(&prims, &camera, rect, local(p)))
            .and_then(|h| h.entity.as_ref())
            .map(|e| e.id().to_owned());
        let to_screen = |p: cw_math::Point3| {
            viewport::project(&camera, rect, p)
                .map(|q| egui::pos2(origin.x + q[0] as f32, origin.y + q[1] as f32))
        };
        let grid_color = if dark {
            egui::Color32::from_gray(60)
        } else {
            egui::Color32::from_gray(205)
        };
        for prim in &prims {
            let id = prim.entity.as_ref().map(|e| e.id().to_owned());
            let is_sel = id.as_ref().is_some_and(|i| selected.contains(i));
            let is_hover = id.is_some() && id == hovered;
            let base = match (&prim.source, &prim.shape) {
                (Source::Grid, _) => grid_color,
                (_, Shape::Point(_)) => egui::Color32::from_rgb(230, 200, 60),
                (_, Shape::Line(..)) => egui::Color32::from_rgb(200, 120, 60),
                (_, Shape::Polygon(_)) => egui::Color32::from_rgb(220, 150, 60),
            };
            let color = if is_sel {
                egui::Color32::from_rgb(40, 140, 255)
            } else if is_hover {
                egui::Color32::from_rgb(120, 190, 255)
            } else {
                base
            };
            let width = if is_sel || is_hover { 2.5 } else { 1.0 };
            match &prim.shape {
                Shape::Point(p) => {
                    if let Some(q) = to_screen(*p) {
                        painter.circle_filled(q, if is_sel || is_hover { 5.0 } else { 3.5 }, color);
                    }
                }
                Shape::Line(a, b) => {
                    if let (Some(a), Some(b)) = (to_screen(*a), to_screen(*b)) {
                        painter.line_segment([a, b], egui::Stroke::new(width, color));
                    }
                }
                Shape::Polygon(pts) => {
                    let s: Option<Vec<egui::Pos2>> = pts.iter().map(|p| to_screen(*p)).collect();
                    if let Some(s) = s {
                        let fill = egui::Color32::from_rgba_unmultiplied(
                            color.r(),
                            color.g(),
                            color.b(),
                            40,
                        );
                        painter.add(egui::Shape::convex_polygon(
                            s,
                            fill,
                            egui::Stroke::new(width, color),
                        ));
                    }
                }
            }
        }
        let view = camera.view_orientation(&doc.scene);
        painter.text(
            response.rect.right_top() + egui::vec2(-12.0, 12.0),
            egui::Align2::RIGHT_TOP,
            if view == ViewOrientation::Arbitrary {
                String::new()
            } else {
                display_label(&format!("{view:?}")).to_uppercase()
            },
            egui::FontId::proportional(13.0),
            ui.visuals().text_color(),
        );
    }

    fn preferences_window(&mut self, ctx: &egui::Context) {
        if !self.show_preferences {
            return;
        }
        let mut open = true;
        let mut changed = false;
        egui::Window::new("Preferences")
            .open(&mut open)
            .resizable(true)
            .show(ctx, |ui| {
                let p = &mut self.app.preferences;
                ui.heading("General");
                let mut orient = p.general.default_modeling_orientation();
                ui.horizontal(|ui| {
                    ui.label("Default modeling orientation");
                    changed |= ui.radio_value(&mut orient, 0, "Y up").changed();
                    changed |= ui.radio_value(&mut orient, 1, "Z up").changed();
                });
                let _ = p.general.set_default_modeling_orientation(orient);
                let mut orbit = p.general.default_orbit();
                ui.horizontal(|ui| {
                    ui.label("Default orbit");
                    changed |= ui.radio_value(&mut orbit, 0, "Constrained").changed();
                    changed |= ui.radio_value(&mut orbit, 1, "Free").changed();
                });
                let _ = p.general.set_default_orbit(orbit);
                changed |= ui
                    .checkbox(
                        &mut p.general.is_zoom_direction_reversed,
                        "Reverse zoom direction",
                    )
                    .changed();
                changed |= ui
                    .checkbox(
                        &mut p.general.is_touchpad_used_for_gestures,
                        "Use touchpad gestures for navigation",
                    )
                    .changed();
                changed |= ui
                    .checkbox(&mut p.general.are_tooltips_shown, "Show tooltips")
                    .changed();
                let mut theme = p.general.user_interface_theme();
                ui.horizontal(|ui| {
                    ui.label("Theme");
                    changed |= ui.radio_value(&mut theme, 1, "Light gray").changed();
                    changed |= ui.radio_value(&mut theme, 2, "Dark blue").changed();
                    changed |= ui
                        .radio_value(&mut theme, 4, "Follow the desktop")
                        .changed();
                });
                let _ = p.general.set_user_interface_theme(theme);
                ui.separator();
                ui.heading("Auto-save and recovery");
                changed |= ui
                    .checkbox(
                        &mut p.general.is_automatic_versioning_enabled,
                        "Automatic versioning",
                    )
                    .changed();
                let mut minutes = p.general.automate_versioning_time_interval();
                changed |= ui
                    .add(
                        egui::Slider::new(&mut minutes, 15..=120)
                            .step_by(5.0)
                            .text("minutes between versions"),
                    )
                    .changed();
                let _ = p.general.set_automate_versioning_time_interval(minutes);
                let mut backup = p.general.automatic_recovery_backup_interval();
                changed |= ui
                    .add(
                        egui::Slider::new(&mut backup, 5..=120)
                            .text("minutes between recovery backups"),
                    )
                    .changed();
                let _ = p.general.set_automatic_recovery_backup_interval(backup);
                ui.separator();
                ui.heading("Units and values");
                let mut prec = p.units.general_precision();
                changed |= ui
                    .add(egui::Slider::new(&mut prec, 0..=9).text("general precision"))
                    .changed();
                let _ = p.units.set_general_precision(prec);
                let mut ang = p.units.angular_precision();
                changed |= ui
                    .add(egui::Slider::new(&mut ang, 0..=9).text("angular precision"))
                    .changed();
                let _ = p.units.set_angular_precision(ang);
                changed |= ui
                    .checkbox(
                        &mut p.units.is_period_decimal_point,
                        "Period as decimal point",
                    )
                    .changed();
                changed |= ui
                    .checkbox(
                        &mut p.units.are_trailing_zeros_hidden,
                        "Hide trailing zeros",
                    )
                    .changed();
                ui.separator();
                ui.heading("Graphics");
                let mut preset = p.graphics.graphics_preset() as i32;
                ui.horizontal(|ui| {
                    changed |= ui.radio_value(&mut preset, 0, "Performance").changed();
                    changed |= ui.radio_value(&mut preset, 1, "Quality").changed();
                    changed |= ui.radio_value(&mut preset, 2, "Custom").changed();
                });
                let _ = p.graphics.set_graphics_preset(preset);
                ui.separator();
                ui.heading("Design");
                let mut direct = p.design.default_design_type
                    == cw_design::preferences::DefaultDesignTypeOption::Direct;
                if ui
                    .checkbox(&mut direct, "New designs are direct (no timeline)")
                    .changed()
                {
                    changed = true;
                    p.design.default_design_type = if direct {
                        cw_design::preferences::DefaultDesignTypeOption::Direct
                    } else {
                        cw_design::preferences::DefaultDesignTypeOption::Parametric
                    };
                }
            });
        if changed {
            self.app.apply_preferences();
        }
        if !open {
            self.show_preferences = false;
            if let Err(e) = self.app.store_user_files() {
                self.status = format!("Preferences were not saved: {e}");
            }
        }
    }

    fn apply_theme(&self, ctx: &egui::Context) {
        let desktop_dark = ctx.system_theme().is_none_or(|t| t == egui::Theme::Dark);
        let theme = self
            .app
            .preferences
            .general
            .active_user_interface_theme(desktop_dark);
        ctx.set_theme(if theme == 1 {
            egui::Theme::Light
        } else {
            egui::Theme::Dark
        });
    }

    fn handle_close_request(&mut self, ctx: &egui::Context) {
        if !ctx.input(|i| i.viewport().close_requested()) {
            return;
        }
        let mut prompter = DesktopPrompter;
        for doc in self.app.modified_documents() {
            if self.app.close(doc, &mut prompter).is_err() {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                return;
            }
        }
        if let Err(e) = self.app.store_user_files() {
            self.status = format!("Settings were not saved: {e}");
        }
    }
}

/// A wheel movement in eighths of a degree (120 per detent, positive forward). A detent
/// arrives as one line; pixel scrolling counts 50 points as a detent.
#[must_use]
pub fn wheel_eighths(unit: egui::MouseWheelUnit, dy: f32) -> f64 {
    let dy = f64::from(dy);
    match unit {
        egui::MouseWheelUnit::Line => dy * 120.0,
        egui::MouseWheelUnit::Point => dy * 120.0 / 50.0,
        egui::MouseWheelUnit::Page => dy * 120.0 * 3.0,
    }
}

/// The design mode a design's tabs filter on (`ApplicableModes`): its design intent.
#[must_use]
pub fn design_mode(design: &cw_design::Design) -> &'static str {
    match design.design_intent() {
        cw_design::DesignIntent::Part => "PART",
        cw_design::DesignIntent::Assembly => "ASSEMBLY",
        cw_design::DesignIntent::Hybrid => "HYBRID",
    }
}

/// The selection id of a timeline item.
#[must_use]
pub fn timeline_entity_id(key: cw_design::EntryKey) -> String {
    format!("{key:?}")
}

fn node_entity(kind: &NodeKind, prims: &[Primitive]) -> Option<crate::selection::EntityRef> {
    match kind {
        NodeKind::Construction(k) => prims
            .iter()
            .find(|p| p.source == Source::Construction(k.clone()))
            .and_then(|p| p.entity.clone())
            .or_else(|| {
                Some(crate::selection::EntityRef::new(
                    construction_category(k),
                    format!("{k:?}"),
                ))
            }),
        NodeKind::Sketch(e) => Some(crate::selection::EntityRef::new(
            "Sketches",
            timeline_entity_id(*e),
        )),
        NodeKind::Body(b) => Some(crate::selection::EntityRef::new("Bodies", format!("{b:?}"))),
        NodeKind::Occurrence(p) => Some(crate::selection::EntityRef::new(
            "Occurrences",
            format!("{p:?}"),
        )),
        _ => None,
    }
}

fn construction_category(k: &cw_design::construction::ConstructionKey) -> &'static str {
    match k.kind() {
        cw_design::construction::ConstructionKind::Plane => "ConstructionPlanes",
        cw_design::construction::ConstructionKind::Axis => "ConstructionLines",
        cw_design::construction::ConstructionKind::Point => "ConstructionPoints",
    }
}

impl eframe::App for Shell {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.draw(ui);
    }
}

impl Shell {
    /// Draws one frame of the window and handles its input.
    pub fn draw(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        self.apply_theme(&ctx);
        self.handle_close_request(&ctx);
        self.handle_keys(&ctx);
        let title = self.app.documents.active().map_or_else(
            || "caddywompus".to_owned(),
            |d| {
                format!(
                    "{}{} — caddywompus",
                    d.name(),
                    if d.is_modified() { "*" } else { "" }
                )
            },
        );
        ctx.send_viewport_cmd(egui::ViewportCommand::Title(title));
        egui::Panel::top("menus").show(ui, |ui| {
            self.menu_bar(ui);
            self.toolbar(ui);
        });
        egui::Panel::bottom("status").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(&self.status);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if let Some(d) = self.app.documents.active() {
                        ui.label(format!("{} selected", d.selection.count()));
                    }
                });
            });
        });
        egui::Panel::bottom("timeline").show(ui, |ui| self.timeline_panel(ui));
        egui::Panel::left("browser")
            .default_size(260.0)
            .show(ui, |ui| {
                ui.strong("BROWSER");
                self.browser_panel(ui);
            });
        egui::CentralPanel::default().show(ui, |ui| self.viewport_panel(ui));
        self.preferences_window(&ctx);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct NoAnswers;

    impl Prompter for NoAnswers {
        fn save_changes(&mut self, _: &str) -> SaveChoice {
            SaveChoice::Cancel
        }
        fn save_path(&mut self, _: &str) -> Option<PathBuf> {
            None
        }
    }

    #[test]
    fn frames_draw_every_part_of_the_window() {
        let mut s = Shell::new(Application::start(None));
        let doc = s.app.documents.active_mut().unwrap();
        doc.design_mut().add_sketch(None).unwrap();
        let ctx = egui::Context::default();
        let input = || egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1280.0, 800.0),
            )),
            ..Default::default()
        };
        let mut shapes = 0;
        for _ in 0..3 {
            let mut out = ctx.run_ui(input(), |ui| s.draw(ui));
            out.textures_delta.clear();
            shapes = out.shapes.len();
        }
        assert!(shapes > 50, "{shapes} shapes");
        // The Design workspace shows its tabs and the first tab's panels.
        assert_eq!(
            s.tab.get("FusionSolidEnvironment").map(String::as_str),
            Some("SolidTab")
        );
        let mode = design_mode(s.app.documents.active().unwrap().design());
        assert_eq!(mode, "HYBRID");
        let tabs = s.app.layout.shown_tabs(
            "FusionSolidEnvironment",
            Some("FusionSolidEnvironment"),
            mode,
            &|_| false,
        );
        assert!(tabs.len() > 3);
        // The viewport saw a real size.
        assert!(s.rect.width > 100.0 && s.rect.height > 100.0);
        s.show_preferences = true;
        ctx.run_ui(input(), |ui| s.draw(ui)).textures_delta.clear();
        assert!(s.show_preferences);
    }

    #[test]
    fn labels_from_ids() {
        assert_eq!(display_label("SolidCreatePanel"), "Solid Create");
        assert_eq!(display_label("FusionPressPullCommand"), "Fusion Press Pull");
        assert_eq!(display_label("SolidTab"), "Solid");
        assert_eq!(display_label("PCB3DTab"), "PCB3D");
        assert_eq!(display_label("Tab"), "Tab");
    }

    #[test]
    fn keys_map_to_key_codes() {
        let ctrl = egui::Modifiers {
            ctrl: true,
            ..Default::default()
        };
        assert_eq!(
            key_value(egui::Key::Z, ctrl),
            Some(shortcuts::CTRL | u32::from(b'Z'))
        );
        assert_eq!(
            key_value(egui::Key::Comma, ctrl),
            Some(shortcuts::CTRL | 0x2c)
        );
        assert_eq!(
            key_value(egui::Key::Num4, ctrl),
            Some(shortcuts::CTRL | u32::from(b'4'))
        );
        assert_eq!(
            key_value(egui::Key::Escape, egui::Modifiers::NONE),
            Some(shortcuts::KEY_ESCAPE)
        );
        assert_eq!(
            key_value(egui::Key::F1, egui::Modifiers::SHIFT),
            Some(shortcuts::SHIFT | 0x0100_0030)
        );
    }

    #[test]
    fn router_runs_application_commands() {
        let mut s = Shell::new(Application::start(None));
        assert!(s.is_available("UndoCommand"));
        assert!(!s.is_available("FusionExtrudeCommand"));
        s.run_command("NewDocumentCommand", "", &mut NoAnswers);
        assert_eq!(s.app.documents.count(), 2);
        s.run_command(
            "ViewVisualStyleCommand",
            "WireframeVisualStyle",
            &mut NoAnswers,
        );
        assert_eq!(s.visual_style(), 3);
        s.run_command("FusionExtrudeCommand", "", &mut NoAnswers);
        assert!(s.status().contains("not available"));
        s.run_command("UndoCommand", "", &mut NoAnswers);
        assert_eq!(s.status(), "Nothing to undo");
        // Save of a never-saved design with the file dialog cancelled reports it.
        s.run_command("SaveDocumentCommand", "", &mut NoAnswers);
        assert!(s.status().starts_with("Save"));
        s.run_command("CycleWorkspacesForwardCommand", "", &mut NoAnswers);
        assert_eq!(
            s.app.layout.active_workspace(),
            Some(NATIVE_WORKSPACES[1].0)
        );
        s.run_command("CycleWorkspacesBackwardCommand", "", &mut NoAnswers);
        s.run_command("CycleWorkspacesBackwardCommand", "", &mut NoAnswers);
        assert_eq!(
            s.app.layout.active_workspace(),
            Some(NATIVE_WORKSPACES[3].0)
        );
        s.run_command("CloseCommand", "", &mut NoAnswers);
        assert_eq!(s.app.documents.count(), 1);
    }

    #[test]
    fn escape_clears_and_delete_removes_selected_items() {
        let mut s = Shell::new(Application::start(None));
        let doc = s.app.documents.active_mut().unwrap();
        let sk = doc.design_mut().add_sketch(None).unwrap();
        doc.selection.add(Selection::new(
            crate::selection::EntityRef::new("Features", timeline_entity_id(sk)),
            None,
        ));
        s.run_command("CancelCommand", "", &mut NoAnswers);
        assert_eq!(s.app.documents.active().unwrap().selection.count(), 0);
        let doc = s.app.documents.active_mut().unwrap();
        doc.selection.add(Selection::new(
            crate::selection::EntityRef::new("Features", timeline_entity_id(sk)),
            None,
        ));
        s.run_command("FusionDeleteCommand", "", &mut NoAnswers);
        assert_eq!(
            timeline::bar(s.app.documents.active().unwrap().design())
                .items
                .len(),
            0
        );
        s.run_command("FusionDeleteCommand", "", &mut NoAnswers);
        assert_eq!(s.status(), "Nothing is selected");
    }
}
