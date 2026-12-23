//! The Data Panel: docked at the far left of the window, 400 px wide, it shows a folder of
//! the local file system instead of a cloud project. It lists the folder's subfolders and
//! the design files it holds that match the filter, as a grid or a list, sorted by name or
//! by last update; a breadcrumb and Back walk the folders, New Folder makes one, Refresh
//! reads the folder again, and opening a design file opens the design.

use std::path::{Path, PathBuf};
use std::time::SystemTime;

use eframe::egui::{self, Align2, FontId, Rect, Sense, Stroke, Ui, pos2, vec2};

use crate::icons::{self, Icon};
use crate::shell::{DesktopPrompter, Shell};
use crate::theme::{font, size};

/// The panel width (fixed, as the product docks it).
pub const WIDTH: f32 = 400.0;

/// The file types the panel lists: the designs the application opens.
pub const EXTENSIONS: [&str; 2] = ["c3d", "f3d"];

/// One entry of the folder.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Entry {
    /// The full path.
    pub path: PathBuf,
    /// The file or folder name.
    pub name: String,
    /// Whether it is a folder.
    pub is_folder: bool,
    /// When it was last changed.
    pub modified: Option<SystemTime>,
}

/// The state of the open panel.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DataPanel {
    /// The folder shown.
    pub folder: PathBuf,
    /// The folders visited before, for Back.
    pub history: Vec<PathBuf>,
    /// View as Grid (otherwise View as List).
    pub grid: bool,
    /// Sort by Name (otherwise Sort by Last Updated).
    pub by_name: bool,
    /// The Filter text.
    pub filter: String,
    /// The name of a folder being made with New Folder.
    pub new_folder: Option<String>,
    /// The folder's entries as last read.
    pub entries: Vec<Entry>,
}

impl DataPanel {
    /// A panel on `folder`, read.
    #[must_use]
    pub fn new(folder: PathBuf) -> Self {
        let mut p = Self {
            folder,
            history: Vec::new(),
            grid: true,
            by_name: true,
            filter: String::new(),
            new_folder: None,
            entries: Vec::new(),
        };
        p.refresh();
        p
    }

    /// Reads the folder again: its subfolders, then the design files, each group sorted.
    pub fn refresh(&mut self) {
        self.entries = read_folder(&self.folder, self.by_name);
    }

    /// Shows `folder`, remembering the current one for Back.
    pub fn enter(&mut self, folder: PathBuf) {
        if folder != self.folder {
            let previous = std::mem::replace(&mut self.folder, folder);
            self.history.push(previous);
        }
        self.refresh();
    }

    /// Back: the folder shown before.
    pub fn back(&mut self) {
        if let Some(f) = self.history.pop() {
            self.folder = f;
            self.refresh();
        }
    }

    /// The entries the filter keeps (case-insensitive, anywhere in the name).
    #[must_use]
    pub fn shown(&self) -> Vec<&Entry> {
        let f = self.filter.trim().to_lowercase();
        self.entries
            .iter()
            .filter(|e| f.is_empty() || e.name.to_lowercase().contains(&f))
            .collect()
    }
}

/// The subfolders and design files of a folder; hidden entries are left out.
#[must_use]
pub fn read_folder(folder: &Path, by_name: bool) -> Vec<Entry> {
    let Ok(dir) = std::fs::read_dir(folder) else {
        return Vec::new();
    };
    let mut folders = Vec::new();
    let mut files = Vec::new();
    for item in dir.flatten() {
        let name = item.file_name().to_string_lossy().into_owned();
        if name.starts_with('.') {
            continue;
        }
        let path = item.path();
        let meta = item.metadata().ok();
        let modified = meta.as_ref().and_then(|m| m.modified().ok());
        if path.is_dir() {
            folders.push(Entry {
                path,
                name,
                is_folder: true,
                modified,
            });
        } else if path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| EXTENSIONS.iter().any(|x| x.eq_ignore_ascii_case(e)))
        {
            files.push(Entry {
                path,
                name,
                is_folder: false,
                modified,
            });
        }
    }
    let sort = |v: &mut Vec<Entry>| {
        if by_name {
            v.sort_by_key(|e| e.name.to_lowercase());
        } else {
            v.sort_by(|a, b| b.modified.cmp(&a.modified));
        }
    };
    sort(&mut folders);
    sort(&mut files);
    folders.extend(files);
    folders
}

/// A modification time as local date and time.
fn when(t: Option<SystemTime>) -> String {
    let Some(t) = t else {
        return String::new();
    };
    let Ok(ts) = jiff::Timestamp::try_from(t) else {
        return String::new();
    };
    ts.to_zoned_datetime(jiff::tz::TimeZone::system())
        .strftime("%b %-d, %Y %-I:%M %p")
        .to_string()
}

/// What the user did in the panel this frame.
enum Act {
    Close,
    Choose,
    Back,
    Enter(PathBuf),
    Open(PathBuf),
    Refresh,
    NewFolder,
    MakeFolder(String),
}

impl Shell {
    /// Opens or closes the panel (the quick-access Data Panel button).
    pub(crate) fn toggle_data_panel(&mut self, open: Option<bool>) {
        let open = open.unwrap_or(self.data_panel.is_none());
        if open {
            if self.data_panel.is_none() {
                let folder = self.data_folder.clone().unwrap_or_else(default_folder);
                self.data_panel = Some(DataPanel::new(folder));
            }
        } else if let Some(p) = self.data_panel.take() {
            self.data_folder = Some(p.folder);
        }
    }

    /// Draws the open panel.
    #[allow(clippy::too_many_lines)]
    pub(crate) fn data_panel_ui(&mut self, ui: &mut Ui) {
        let pal = self.pal;
        let Some(panel) = self.data_panel.as_mut() else {
            return;
        };
        let full = ui.max_rect();
        ui.painter().rect_filled(full, 0.0, pal.surface_200);
        let mut acts = Vec::new();
        // The header: the folder name and Close Data Panel.
        let header = Rect::from_min_size(full.min, vec2(full.width(), size::APP_BAR));
        ui.painter().rect_filled(header, 0.0, pal.surface_300);
        let title = panel.folder.file_name().map_or_else(
            || panel.folder.display().to_string(),
            |n| n.to_string_lossy().into_owned(),
        );
        ui.painter().text(
            pos2(header.left() + 12.0, header.center().y),
            Align2::LEFT_CENTER,
            &title,
            FontId::proportional(font::BODY),
            pal.text,
        );
        let close = Rect::from_center_size(
            pos2(header.right() - 16.0, header.center().y),
            vec2(16.0, 16.0),
        );
        icons::paint(ui.painter(), close, Icon::Close, pal.icon);
        if ui
            .interact(close, ui.scope_id().with("dp-close"), Sense::click())
            .on_hover_text("Close Data Panel")
            .clicked()
        {
            acts.push(Act::Close);
        }
        let mut body = full;
        body.min.y = header.bottom();
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(body.shrink(8.0)));
        let ui = &mut child;
        // The action row.
        ui.horizontal(|ui| {
            if ui.button("Open Folder…").clicked() {
                acts.push(Act::Choose);
            }
            if ui.button("New Folder").clicked() {
                acts.push(Act::NewFolder);
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button("⟳").on_hover_text("Refresh").clicked() {
                    acts.push(Act::Refresh);
                }
                let sort = if panel.by_name {
                    "Sort by Name"
                } else {
                    "Sort by Last Updated"
                };
                egui::ComboBox::from_id_salt("dp-sort")
                    .selected_text(sort)
                    .show_ui(ui, |ui| {
                        if ui.selectable_label(panel.by_name, "Sort by Name").clicked() {
                            panel.by_name = true;
                            acts.push(Act::Refresh);
                        }
                        if ui
                            .selectable_label(!panel.by_name, "Sort by Last Updated")
                            .clicked()
                        {
                            panel.by_name = false;
                            acts.push(Act::Refresh);
                        }
                    });
                if ui
                    .selectable_label(!panel.grid, "☰")
                    .on_hover_text("View as List")
                    .clicked()
                {
                    panel.grid = false;
                }
                if ui
                    .selectable_label(panel.grid, "▦")
                    .on_hover_text("View as Grid")
                    .clicked()
                {
                    panel.grid = true;
                }
            });
        });
        if let Some(name) = panel.new_folder.as_mut() {
            ui.horizontal(|ui| {
                let r = ui.text_edit_singleline(name);
                r.request_focus();
                if ui.button("OK").clicked()
                    || (r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)))
                {
                    acts.push(Act::MakeFolder(name.clone()));
                }
                if ui.button("Cancel").clicked() || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                    acts.push(Act::MakeFolder(String::new()));
                }
            });
        }
        // The breadcrumb, with Back.
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(!panel.history.is_empty(), egui::Button::new("‹"))
                .on_hover_text("Back")
                .clicked()
            {
                acts.push(Act::Back);
            }
            let mut acc = PathBuf::new();
            let parts: Vec<_> = panel.folder.components().collect();
            for (i, c) in parts.iter().enumerate() {
                acc.push(c);
                let text = match c {
                    std::path::Component::RootDir => "/".to_owned(),
                    other => other.as_os_str().to_string_lossy().into_owned(),
                };
                if i + 1 == parts.len() {
                    ui.strong(text);
                } else {
                    if ui.link(text).clicked() {
                        acts.push(Act::Enter(acc.clone()));
                    }
                    ui.label("›");
                }
            }
        });
        ui.add(
            egui::TextEdit::singleline(&mut panel.filter)
                .hint_text("Filter")
                .desired_width(f32::INFINITY),
        );
        ui.add_space(4.0);
        let shown: Vec<Entry> = panel.shown().into_iter().cloned().collect();
        egui::ScrollArea::vertical().show(ui, |ui| {
            if shown.is_empty() {
                ui.weak("(empty)");
                return;
            }
            let activate = |e: &Entry, acts: &mut Vec<Act>| {
                if e.is_folder {
                    acts.push(Act::Enter(e.path.clone()));
                } else {
                    acts.push(Act::Open(e.path.clone()));
                }
            };
            if panel.grid {
                let cell = vec2(120.0, 120.0);
                ui.horizontal_wrapped(|ui| {
                    for e in &shown {
                        let (r, resp) = ui.allocate_exact_size(cell, Sense::click());
                        if resp.hovered() {
                            ui.painter().rect_filled(r, 0.0, pal.hover);
                        }
                        let thumb = Rect::from_min_size(r.min + vec2(10.0, 6.0), vec2(100.0, 76.0));
                        ui.painter().rect_filled(thumb, 0.0, pal.surface_100);
                        ui.painter().rect_stroke(
                            thumb,
                            0.0,
                            Stroke::new(1.0, pal.palette_border()),
                            egui::StrokeKind::Inside,
                        );
                        let icon = if e.is_folder {
                            Icon::Folder
                        } else {
                            Icon::Component
                        };
                        icons::paint(ui.painter(), icons::centred(thumb, 32.0), icon, pal.icon);
                        ui.painter().text(
                            pos2(r.center().x, thumb.bottom() + 4.0),
                            Align2::CENTER_TOP,
                            elide(&e.name, 18),
                            FontId::proportional(font::BODY),
                            pal.text,
                        );
                        if !e.is_folder {
                            ui.painter().text(
                                pos2(r.center().x, thumb.bottom() + 20.0),
                                Align2::CENTER_TOP,
                                when(e.modified),
                                FontId::proportional(font::CAPTION),
                                pal.icon,
                            );
                        }
                        let resp = resp.on_hover_text(&e.name);
                        if resp.double_clicked() || (e.is_folder && resp.clicked()) {
                            activate(e, &mut acts);
                        }
                        resp.context_menu(|ui| {
                            if ui.button("Open").clicked() {
                                activate(e, &mut acts);
                                ui.close();
                            }
                        });
                    }
                });
            } else {
                for e in &shown {
                    let (r, resp) =
                        ui.allocate_exact_size(vec2(ui.available_width(), 40.0), Sense::click());
                    if resp.hovered() {
                        ui.painter().rect_filled(r, 0.0, pal.hover);
                    }
                    let icon = if e.is_folder {
                        Icon::Folder
                    } else {
                        Icon::Component
                    };
                    icons::paint(
                        ui.painter(),
                        Rect::from_min_size(
                            pos2(r.left() + 6.0, r.center().y - 12.0),
                            vec2(24.0, 24.0),
                        ),
                        icon,
                        pal.icon,
                    );
                    ui.painter().text(
                        pos2(r.left() + 40.0, r.top() + 6.0),
                        Align2::LEFT_TOP,
                        &e.name,
                        FontId::proportional(font::BODY),
                        pal.text,
                    );
                    ui.painter().text(
                        pos2(r.left() + 40.0, r.bottom() - 6.0),
                        Align2::LEFT_BOTTOM,
                        when(e.modified),
                        FontId::proportional(font::CAPTION),
                        pal.icon,
                    );
                    if resp.double_clicked() || (e.is_folder && resp.clicked()) {
                        activate(e, &mut acts);
                    }
                    resp.context_menu(|ui| {
                        if ui.button("Open").clicked() {
                            activate(e, &mut acts);
                            ui.close();
                        }
                    });
                }
            }
        });
        for act in acts {
            match act {
                Act::Close => self.toggle_data_panel(Some(false)),
                Act::Choose => {
                    if let Some(f) = rfd::FileDialog::new()
                        .set_title("Open Folder")
                        .set_directory(
                            &self
                                .data_panel
                                .as_ref()
                                .map_or_else(default_folder, |p| p.folder.clone()),
                        )
                        .pick_folder()
                        && let Some(p) = self.data_panel.as_mut()
                    {
                        p.enter(f);
                    }
                }
                Act::Back => {
                    if let Some(p) = self.data_panel.as_mut() {
                        p.back();
                    }
                }
                Act::Enter(f) => {
                    if let Some(p) = self.data_panel.as_mut() {
                        p.enter(f);
                    }
                }
                Act::Refresh => {
                    if let Some(p) = self.data_panel.as_mut() {
                        p.refresh();
                    }
                }
                Act::NewFolder => {
                    if let Some(p) = self.data_panel.as_mut() {
                        p.new_folder = Some("New Folder".to_owned());
                    }
                }
                Act::MakeFolder(name) => {
                    if let Some(p) = self.data_panel.as_mut() {
                        p.new_folder = None;
                        let name = name.trim();
                        if !name.is_empty() {
                            let path = p.folder.join(name);
                            if path.exists() {
                                self.status = format!("Folder {name} already exists.");
                            } else if let Err(e) = std::fs::create_dir(&path) {
                                self.status = format!("New Folder: {e}");
                            }
                            p.refresh();
                        }
                    }
                }
                Act::Open(path) => self.open_file(&path, &mut DesktopPrompter),
            }
        }
    }
}

/// The folder the panel starts on: the user's documents folder, else the home folder.
fn default_folder() -> PathBuf {
    let home = std::env::var_os("HOME").map_or_else(|| PathBuf::from("/"), PathBuf::from);
    let docs = home.join("Documents");
    if docs.is_dir() { docs } else { home }
}

/// A name cut to `n` characters with an ellipsis.
fn elide(s: &str, n: usize) -> String {
    if s.chars().count() <= n {
        s.to_owned()
    } else {
        let mut t: String = s.chars().take(n.saturating_sub(1)).collect();
        t.push('…');
        t
    }
}
