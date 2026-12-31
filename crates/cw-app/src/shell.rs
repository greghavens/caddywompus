//! The Linux desktop shell: one native window (Wayland or X11) laid out as the reference
//! application: the application bar, the command toolbar with the workspace switcher, tabs
//! and panels, the canvas with the browser, view cube and navigation bar over it, and the
//! timeline ([`crate::chrome`], [`crate::canvas`]).
//!
//! Commands from menus, toolbar buttons and shortcuts go through one router
//! ([`Shell::run_command`]): the application's own commands (new, open, save, export, close,
//! undo, redo, preferences, visual styles, cancel and commit, delete, workspace cycling) run
//! here; any other id runs through the command definitions when one is registered for it,
//! and otherwise reports that the command is not available.
//!
//! The Unsaved changes prompt is drawn in the window ([`crate::save_prompt`]); files are
//! chosen in the desktop's own dialogs (XDG portal), and short yes/no questions use the
//! desktop's message boxes.

use std::collections::BTreeMap;
use std::path::PathBuf;

use eframe::egui;

use crate::app::{Application, NATIVE_WORKSPACES, UserFiles};
use crate::browser::{BrowserView, NodeKind};
use crate::camera::Camera;
use crate::canvas::CanvasSettings;
use crate::chrome::{CLOUD_COMMANDS, Chrome, is_chrome_command};
use crate::documents::{DocId, Prompter, SaveChoice};
use crate::shortcuts::{self, KeyOutcome};
use crate::theme::{Palette, Theme, size};
use crate::timeline::{self, Action};
use crate::viewport::{self, DEFAULT_VISUAL_STYLE, Primitive, Source, VISUAL_STYLES, ViewRect};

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

/// The Unsaved changes prompt: Save, Don't Save, Cancel.
fn ask_save(message: &str) -> SaveChoice {
    let answer = rfd::MessageDialog::new()
        .set_level(rfd::MessageLevel::Warning)
        .set_title("Unsaved changes")
        .set_description(message)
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

/// The question before a view is placed on a drawing whose design has changed.
pub const GET_LATEST_FOR_PLACEMENT: &str =
    "Version mismatch. Get Latest to proceed with view placement?";

/// The desktop dialogs as the documents' prompter.
#[derive(Debug, Default)]
pub struct DesktopPrompter;

impl Prompter for DesktopPrompter {
    fn save_changes(&mut self, name: &str) -> SaveChoice {
        ask_save(&format!(
            "Changes to {name} have not been saved. They are lost unless you save them now."
        ))
    }

    fn save_recovered_changes(&mut self, name: &str) -> SaveChoice {
        ask_save(&format!(
            "If you don't save {name}, its recovery copy is deleted."
        ))
    }

    fn open_recovered_instead(&mut self, name: &str) -> bool {
        rfd::MessageDialog::new()
            .set_level(rfd::MessageLevel::Warning)
            .set_title("Open recovery document instead?")
            .set_description(format!(
                "{name} has a recovery copy left when the application last closed unexpectedly. \
                 Open the recovery copy instead? If you don't, the copy is deleted."
            ))
            .set_buttons(rfd::MessageButtons::YesNo)
            .show()
            == rfd::MessageDialogResult::Yes
    }

    fn get_latest_for_view_placement(&mut self) -> bool {
        rfd::MessageDialog::new()
            .set_level(rfd::MessageLevel::Warning)
            .set_description(GET_LATEST_FOR_PLACEMENT)
            .set_buttons(rfd::MessageButtons::OkCancel)
            .show()
            == rfd::MessageDialogResult::Ok
    }

    fn close_conflicting_document(&mut self, name: &str) -> bool {
        rfd::MessageDialog::new()
            .set_level(rfd::MessageLevel::Warning)
            .set_title("Recovery conflicts with open document")
            .set_description(format!(
                "The file of {name} is open. Close it so the recovered document can open in \
                 its place?"
            ))
            .set_buttons(rfd::MessageButtons::YesNo)
            .show()
            == rfd::MessageDialogResult::Yes
    }

    fn confirm_delete_recovered(&mut self, names: &[String]) -> bool {
        let (title, text) = if let [one] = names {
            ("Delete recovery document", format!("Delete {one}?"))
        } else {
            (
                "Delete recovery documents",
                format!("Delete these recovery documents?\n{}", names.join("\n")),
            )
        };
        rfd::MessageDialog::new()
            .set_level(rfd::MessageLevel::Warning)
            .set_title(title)
            .set_description(text)
            .set_buttons(rfd::MessageButtons::YesNo)
            .show()
            == rfd::MessageDialogResult::Yes
    }

    fn electronics_path(&mut self, name: &str, ext: &str) -> Option<PathBuf> {
        rfd::FileDialog::new()
            .set_file_name(format!("{name}.{ext}"))
            .add_filter("Electronics", &[ext])
            .save_file()
            .map(|p| p.with_extension(ext))
    }
    fn drawing_path(&mut self, name: &str) -> Option<PathBuf> {
        rfd::FileDialog::new()
            .set_file_name(format!("{name}.f2d"))
            .add_filter("Drawing", &["f2d"])
            .save_file()
            .map(|p| p.with_extension("f2d"))
    }

    fn save_path(&mut self, suggested_name: &str) -> Option<PathBuf> {
        rfd::FileDialog::new()
            .set_title("Save Document As")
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

/// Commands that do what another command does: the Simulation workspace's copies of the
/// selection, visibility and measure tools, and Compute Unresolved (computing all also
/// computes what is unresolved).
const ALIASES: [(&str, &str); 7] = [
    ("SimIsolateCommand", "IsolateCmd"),
    ("SimUnisolateCommand", "UnisolateCmd"),
    ("SimMeasureCommand", "MeasureCommand"),
    (
        "SimSelectBodiesBySizeCommand",
        "FusionSelectBodiesBySizeCommand",
    ),
    ("SimSelectByInvertCommand", "SelectByInvertCommand"),
    ("SimVisibilityAllCommand", "ShowAllBodiesCmd"),
    ("FusionComputeUnresolvedCommand", "FusionComputeAllCommand"),
];

/// A drag in the viewport.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Drag {
    /// A selection window from this screen point.
    Window([f64; 2]),
    /// A freeform selection outline, in screen points.
    Freeform(Vec<[f64; 2]>),
    /// A paint selection in progress.
    Paint,
}

/// The window's state.
pub struct Shell {
    /// The application model.
    pub app: Application,
    pub(crate) browsers: BTreeMap<DocId, BrowserView>,
    pub(crate) tab: BTreeMap<String, String>,
    pub(crate) status: String,
    visual_style: i32,
    pub(crate) show_preferences: bool,
    pub(crate) drag: Option<Drag>,
    pub(crate) rect: ViewRect,
    pub(crate) renaming: Option<(cw_design::EntryKey, String)>,
    /// The colours in use.
    pub(crate) pal: Palette,
    /// The window chrome state.
    pub chrome: Chrome,
    /// The canvas settings.
    pub canvas: CanvasSettings,
    /// A camera move in progress: from, to, start time.
    pub(crate) transition: Option<(Camera, Camera, Option<f64>)>,
    /// The marking menu shows the sketch ring.
    pub(crate) marking_sketch: bool,
    /// Whether the cursor was over geometry when the marking menu opened.
    pub(crate) marking_over_geometry: bool,
    /// The four split viewports, when Multiple Views is on.
    pub(crate) split_views: Option<crate::canvas::SplitViews>,
    /// The named views saved per document.
    pub(crate) saved_views: std::collections::HashMap<DocId, Vec<crate::menu_commands::SavedView>>,
    /// Change Design Type while open: the chosen type's index.
    pub(crate) design_type_dialog: Option<usize>,
    /// The isolated bodies and components per document (selection ids).
    pub(crate) isolated: std::collections::HashMap<DocId, Vec<NodeKind>>,
    /// The component being renamed and the name typed so far.
    pub(crate) component_rename: Option<(cw_design::ComponentKey, String)>,
    /// The Preferences dialog while open.
    pub(crate) prefs: Option<crate::prefs_dialog::PrefsDialog>,
    /// The window context while a frame is drawn.
    pub(crate) ctx: Option<egui::Context>,
    /// Crash recovery: this session's backups and the recovered documents.
    pub(crate) recovery: Option<crate::recovery::Recovery>,
    /// The Recovered Documents dialog while open.
    pub(crate) recovery_dialog: Option<crate::recovery_ui::RecoveryDialog>,
    /// When the last backup round ran.
    pub(crate) last_backup: Option<std::time::Instant>,
    /// The ground plane placement (Ground Plane Offset).
    pub(crate) ground_plane: crate::ground_dialog::GroundPlane,
    /// The Ground Plane Offset dialog while open.
    pub(crate) ground_dialog: Option<crate::ground_dialog::GroundPlane>,
    /// The open Offset Plane or Midplane dialog.
    pub(crate) design_dialog: Option<crate::design_cmds::DesignDialog>,
    pub(crate) construction_dialog: Option<crate::construction_cmds::ConstructionDialog>,
    pub(crate) inspect_dialog: Option<crate::inspect::InspectDialog>,
    pub(crate) drag_mode: crate::select_tools::DragMode,
    pub(crate) priority: crate::select_tools::Priority,
    pub(crate) size_dialog: Option<crate::select_tools::SizeDialog>,
    pub(crate) name_dialog: Option<String>,
    pub(crate) params_dialog: Option<crate::params_dialog::ParamsDialog>,
    /// Display Component Colors is on.
    pub(crate) component_colors: bool,
    /// The Change Active Units dialog while open.
    pub(crate) units_dialog: Option<crate::units_dialog::UnitsDialog>,
    /// The orbit centre set by Set Orbit Center (none: the camera target).
    pub(crate) orbit_center: Option<cw_math::Point3>,
    /// Set Orbit Center waits for a click.
    pub(crate) picking_orbit_center: bool,
    /// The documents waiting for the Unsaved changes prompt.
    pub(crate) close_prompts: crate::save_prompt::ClosePrompts,
    /// The Grid Settings or Set Increments dialog while open.
    pub(crate) grid_dialog: Option<crate::grid_dialogs::GridDialog>,
    /// The sketch being edited.
    pub(crate) sketch: Option<crate::modeling::SketchSession>,
    /// The open Create Sketch, Extrude, Hole or Circular Pattern command.
    pub(crate) feature_dialog: Option<crate::modeling::FeatureDialog>,
    /// The sketch tool chosen before a sketch was placed.
    pub(crate) pending_tool: Option<crate::modeling::SketchTool>,
    /// The meshes of the active design's bodies.
    pub(crate) meshes: crate::modeling::MeshCache,
    /// The sketch whose contextual tab was last brought forward.
    pub(crate) sketch_tab_for: Option<String>,
    /// The open Hole command has sized itself to its first face.
    /// The design's snap ruler.
    pub(crate) snap: crate::snap::SnapRuler,
    /// The main window's width in pixels.
    pub(crate) window_width: f64,
    /// The Data Panel while open.
    pub(crate) data_panel: Option<crate::data_panel::DataPanel>,
    /// The folder the Data Panel last showed.
    pub(crate) data_folder: Option<PathBuf>,
    /// The open Appearance or Physical Material palette.
    pub(crate) material_dialog: Option<crate::material_dialogs::MaterialDialog>,
    /// The placed body meshes.
    pub(crate) placed_meshes: crate::modeling::PlacedMeshCache,
    /// The pictures of the bodies in the viewports.
    pub(crate) pictures: crate::scene::Pictures,
    /// In-canvas rendering and its dialogs.
    pub(crate) in_canvas: crate::in_canvas::InCanvas,
    /// Whether the viewport being drawn is the active one of Multiple Views.
    pub(crate) pane_active: bool,
    /// A picture of the canvas to write as it is drawn next.
    pub(crate) capture_request: Option<crate::in_canvas::CaptureRequest>,
    /// The open designs' animations.
    pub(crate) animations: crate::animation::Animations,
    /// The open Animation dialog.
    pub(crate) animation_dialog: Option<crate::animation::AnimationDialog>,
    /// The open sketch edit dialog.
    pub(crate) sketch_edit: Option<crate::sketch_tools::EditDialog>,
    /// The click edit in use in the sketch (Trim or Break).
    pub(crate) click_edit: Option<&'static str>,
    /// The open body command.
    pub(crate) body_dialog: Option<crate::body_cmds::BodyDialog>,
    pub(crate) plastic_dialog: Option<crate::plastics::PlasticDialog>,
    pub(crate) feature_edit: Option<crate::edit_feature::EditSession>,
    pub(crate) sheet_dialog: Option<crate::sheet_metal::Flange>,
    /// The dialogs of exchange files.
    pub(crate) exchange: crate::exchange::Exchange,
    /// The open Export Flat Pattern dialog.
    pub(crate) flat_export: Option<crate::sheet_metal::FlatExport>,
    pub(crate) flat_view: Option<crate::sheet_metal::FlatView>,
    pub(crate) stock_preview: Option<crate::manufacturing::Preview>,
    pub(crate) machining_input: Option<crate::manufacturing::Dialog>,
    pub(crate) study_input: Option<crate::simulation::Setup>,
    /// The scripting, MCP and compute services, once started.
    pub services: Option<crate::services::Services>,
    pub(crate) mcp_capture: bool,
    /// The Text Commands palette, once the services run.
    pub(crate) text_palette: Option<crate::text_palette::TextPalette>,
    /// The MCP options while the Preferences dialog is open.
    pub(crate) mcp_prefs: Option<crate::mcp_prefs::McpPrefs>,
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
    let environment =
        cw_platform::launch::Environment::read(|key| std::env::var(key).unwrap_or_default());
    environment.wait_for_parent();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let launch = cw_platform::launch::Launch::parse(&args, false);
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
        Box::new(move |cc| {
            let mut shell = Shell::new(Application::start(UserFiles::for_user()));
            let recovery = crate::recovery::Recovery::default_root()
                .and_then(|root| crate::recovery::Recovery::start(&root).ok());
            shell.start_recovery(recovery);
            if let Some(folders) = crate::services::ServiceFolders::for_user() {
                let ctx = cc.egui_ctx.clone();
                let wake: std::sync::Arc<dyn Fn() + Send + Sync> =
                    std::sync::Arc::new(move || ctx.request_repaint());
                shell.services = Some(crate::services::Services::start(folders, &args, Some(wake)));
            }
            shell.open_launch_files(&launch, &mut DesktopPrompter);
            Ok(Box::new(shell))
        }),
    )
}

impl Shell {
    fn open_launch_files(
        &mut self,
        launch: &cw_platform::launch::Launch,
        prompter: &mut dyn Prompter,
    ) {
        for (index, path) in launch.files.iter().enumerate() {
            if launch.recipes.contains(&index) {
                let result = self.open_recipe(path);
                self.report_result("Open", result);
            } else {
                self.open_file(path, prompter);
            }
        }
    }

    fn open_recipe(&mut self, path: &std::path::Path) -> crate::error::AppResult<()> {
        let bytes =
            std::fs::read(path).map_err(|e| crate::error::AppError::bad_call(e.to_string()))?;
        let import = cw_design::recipe::import_zip(&bytes)?;
        let docs = &mut self.app.documents;
        let previous = docs
            .new_scene
            .replace(crate::camera::SceneOrientation::z_up());
        let id = docs.add(import.design);
        docs.new_scene = previous;
        let doc = docs.get_mut(id).expect("newly added document");
        if !import.name.is_empty() {
            doc.set_name(&import.name)?;
        }
        let bounds = doc
            .design()
            .solid_bodies()
            .iter()
            .map(cw_brep::BRepBody::bounding_box)
            .reduce(|mut a, b| {
                a.combine(&b);
                a
            });
        if let Some(b) = bounds {
            doc.camera.fit_box(b.min, b.max, self.rect.aspect());
        }
        self.app.sync_workspace();
        Ok(())
    }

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
            pal: Palette::of(Theme::LightGray),
            chrome: Chrome::default(),
            canvas: CanvasSettings::default(),
            transition: None,
            marking_sketch: false,
            marking_over_geometry: false,
            split_views: None,
            saved_views: std::collections::HashMap::new(),
            design_type_dialog: None,
            isolated: std::collections::HashMap::new(),
            component_rename: None,
            ctx: None,
            prefs: None,
            recovery: None,
            recovery_dialog: None,
            last_backup: None,
            grid_dialog: None,
            close_prompts: crate::save_prompt::ClosePrompts::default(),
            orbit_center: None,
            units_dialog: None,
            ground_plane: crate::ground_dialog::GroundPlane::default(),
            ground_dialog: None,
            design_dialog: None,
            construction_dialog: None,
            inspect_dialog: None,
            drag_mode: crate::select_tools::DragMode::Window,
            priority: crate::select_tools::Priority::None,
            size_dialog: None,
            name_dialog: None,
            params_dialog: None,
            component_colors: false,
            picking_orbit_center: false,
            sketch: None,
            feature_dialog: None,
            pending_tool: None,
            meshes: None,
            sketch_tab_for: None,
            snap: crate::snap::SnapRuler::default(),
            window_width: 0.0,
            data_panel: None,
            data_folder: None,
            material_dialog: None,
            placed_meshes: None,
            pictures: crate::scene::Pictures::default(),
            in_canvas: crate::in_canvas::InCanvas::default(),
            pane_active: true,
            capture_request: None,
            animations: std::collections::HashMap::new(),
            animation_dialog: None,
            sketch_edit: None,
            click_edit: None,
            body_dialog: None,
            flat_view: None,
            sheet_dialog: None,
            exchange: crate::exchange::Exchange::default(),
            flat_export: None,
            plastic_dialog: None,
            feature_edit: None,
            stock_preview: None,
            machining_input: None,
            study_input: None,
            services: None,
            mcp_capture: false,
            text_palette: None,
            mcp_prefs: None,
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
        if let Some((_, target)) = ALIASES.iter().find(|(a, _)| *a == id) {
            return self.is_available(target);
        }
        crate::electronics::available(id)
            || crate::paper::available(id)
            || crate::manufacturing::available(id)
            || crate::simulation::IDS.contains(&id)
            || SHELL_COMMANDS.contains(&id)
            || crate::modeling::IDS.contains(&id)
            || crate::edit_feature::IDS.contains(&id)
            || crate::material_dialogs::IDS.contains(&id)
            || crate::animation::IDS.contains(&id)
            || crate::construction_cmds::IDS.contains(&id)
            || crate::inspect::IDS.contains(&id)
            || crate::exchange::IDS.contains(&id)
            || crate::select_tools::IDS.contains(&id)
            || crate::sketch_tools::IDS.contains(&id)
            || crate::sketch_constraints::IDS.contains(&id)
            || crate::body_cmds::IDS.contains(&id)
            || crate::modeling::forms::IDS.contains(&id)
            || id == crate::params_dialog::ID
            || id == "MaterialCommand"
            || id == "FusionViewColorCyclingToggleCmd"
            || id == "FusionDragCompControlsCmd"
            || is_chrome_command(id)
            || self.app.definitions.contains(id)
    }

    pub(crate) fn report_result<T>(
        &mut self,
        what: &str,
        r: crate::error::AppResult<T>,
    ) -> Option<T> {
        self.report(what, r)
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
        if let Some((_, target)) = ALIASES.iter().find(|(a, _)| *a == id) {
            self.run_command(target, argument, prompter);
            return;
        }
        if self.run_electronics(id, argument) || self.run_drawing(id, argument) {
            return;
        }
        if self.before_command(id) {
            return;
        }
        match id {
            "NewDocumentCommand" => {
                self.app.new_design();
            }
            "OpenCommand" | "OpenDocumentCommand" => {
                let own = ["c3d", "f3d", "f2d", "f2t", "sch", "brd", "lbr"];
                let exchange = crate::exchange::OPEN_EXTENSIONS;
                if let Some(path) = rfd::FileDialog::new()
                    .set_title("Open")
                    .add_filter("All Supported Files", &[&own[..], &exchange[..]].concat())
                    .add_filter("Designs, drawings and electronics", &own)
                    .add_filter("Exchange files", &exchange)
                    .pick_file()
                {
                    self.open_file(&path, prompter);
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
                    let output = self
                        .app
                        .documents
                        .get(doc)
                        .and_then(|d| d.suggested_path(prompter));
                    if let Some(path) = output {
                        let r = self.app.save_as(doc, &path, "");
                        self.report("Save As", r);
                    }
                }
            }
            "ExportFlatPatternCmd" => self.export_flat_command(argument),
            "ExportCommand" => self.export_command(argument),
            "CloseCommand" => {
                if let Some(doc) = self.app.documents.active_id() {
                    self.request_close(doc);
                }
            }
            "UndoCommand" => {
                let r = self.app.undo();
                if self.report("Undo", r) == Some(false) {
                    self.status = "Nothing to undo".to_owned();
                }
                self.settle_edits();
            }
            "RedoCommand" => {
                let r = self.app.redo();
                if self.report("Redo", r) == Some(false) {
                    self.status = "Nothing to redo".to_owned();
                }
                self.settle_edits();
            }
            "PreferencesCommand" => self.show_preferences = true,
            "NotifyAutoSaveFilesCommand" => self.open_recovery_dialog(),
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
            other if is_chrome_command(other) => {
                self.chrome.run(other, self.ctx.as_ref());
            }
            "DashboardModeSwitchCommand" => self.toggle_data_panel(None),
            "DashboardModeOpenCommand" => self.toggle_data_panel(Some(true)),
            "DashboardModeCloseCommand" => self.toggle_data_panel(Some(false)),
            other if CLOUD_COMMANDS.contains(&other) => {
                self.status = format!(
                    "{} needs the vendor's cloud service",
                    crate::labels::label(other)
                );
            }
            other if self.run_exchange(other, argument) => {}
            other if self.run_material_command(other) => {}
            other if self.run_animation_command(other) => {}
            other if self.run_design_command(other) => {}
            other if self.run_construction_command(other) => {}
            other if self.run_inspect_command(other) => {}
            other if self.run_select_command(other) => {}
            other if self.run_params_command(other) => {}
            "MaterialCommand" => self.run_command("PhysicalMaterialCommand", "", prompter),
            "FusionViewColorCyclingToggleCmd" => self.component_colors = !self.component_colors,
            "FusionDragCompControlsCmd" => {
                self.chrome.component_drag = !self.chrome.component_drag;
            }
            other if self.run_edit_command(other, argument) => {}
            other if self.run_sketch_constraint_command(other) => {}
            other if self.run_sketch_tool_command(other) => {}
            other if self.run_manufacturing(other) => {}
            other if self.run_simulation(other, argument) => {}
            other if self.run_form_command(other) => {}
            other if self.run_sheet_command(other) => {}
            other if self.run_plastic_command(other) => {}
            other if self.run_body_command(other) => {}
            other if self.run_modeling_command(other) => {}
            other if self.run_canvas_command(other, argument) => {}
            other if self.run_in_canvas_command(other) => {}
            other if self.run_menu_command(other) => {}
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
                    self.status = format!("{} is not available yet", crate::labels::label(other));
                }
            }
        }
    }

    fn cancel(&mut self) {
        if self.abandon_feature_edit() {
            return;
        }
        if self.plastic_dialog.take().is_some() {
            return;
        }
        if self.sheet_dialog.take().is_some() {
            return;
        }
        if self.in_flat_pattern() {
            self.run_sheet_command(crate::sheet_metal::FINISH);
            return;
        }
        if self.stock_preview.take().is_some() || self.machining_input.take().is_some() {
            return;
        }
        if self.study_input.take().is_some() {
            return;
        }
        if self.chrome.nav_mode.take().is_some() || self.chrome.marking.take().is_some() {
            return;
        }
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
        if self.delete_selected_curves() {
            return;
        }
        let nodes = self.selected_nodes();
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
        // A component's instance goes by itself, a body with the feature that made it.
        let (mut makers, mut loose) = (Vec::new(), Vec::new());
        for node in &nodes {
            let gone = match &node.kind {
                crate::browser::NodeKind::Occurrence(path) => {
                    doc.design_mut().delete_occurrence(path.clone()).map(|_| ())
                }
                crate::browser::NodeKind::Body(key) => {
                    match doc.design().body_timeline_object(*key) {
                        Ok(Some(maker)) if !makers.contains(&maker) => makers.push(maker),
                        // Without history the body itself goes.
                        Ok(None) => loose.push(*key),
                        _ => {}
                    }
                    Ok(())
                }
                _ => Ok(()),
            };
            if let Err(e) = gone {
                failures.push(e.message().to_owned());
            }
        }
        for maker in makers {
            if let Err(e) = timeline::apply(doc.design_mut(), &Action::Delete(maker)) {
                failures.push(e.message().to_owned());
            }
        }
        let bodies: Vec<usize> = (doc.design().solid_body_keys().iter())
            .filter(|(_, k)| loose.contains(k))
            .map(|(i, _)| *i)
            .collect();
        if !bodies.is_empty()
            && let Err(e) = doc.design_mut().add_remove_bodies(&bodies)
        {
            failures.push(e.message().to_owned());
        }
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

/// The design mode a design's tabs filter on (`ApplicableModes`): its design intent. An
/// assembly design without a design-experience record allows modeling, so it is
/// `ASSEMBLY_MODELING`.
#[must_use]
pub fn design_mode(design: &cw_design::Design) -> &'static str {
    match design.design_intent() {
        cw_design::DesignIntent::Part => "PART",
        cw_design::DesignIntent::Assembly => "ASSEMBLY_MODELING",
        cw_design::DesignIntent::Hybrid => "HYBRID",
    }
}

/// The selection id of a timeline item.
#[must_use]
pub fn timeline_entity_id(key: cw_design::EntryKey) -> String {
    format!("{key:?}")
}

/// Map tree nodes to the same selection entities as the viewport. Some
/// history bodies have no corresponding visible solid (for example a sheet).
pub(crate) struct BrowserEntities {
    construction: Vec<Primitive>,
    solid_slots: BTreeMap<cw_design::BodyKey, usize>,
}
impl BrowserEntities {
    pub(crate) fn new(design: &cw_design::Design) -> Self {
        Self {
            construction: viewport::construction_scene(design),
            solid_slots: design
                .solid_body_keys()
                .into_iter()
                .map(|(i, k)| (k, i))
                .collect(),
        }
    }
    pub(crate) fn resolve(&self, kind: &NodeKind) -> Option<crate::selection::EntityRef> {
        match kind {
            NodeKind::Construction(k) => self
                .construction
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
            NodeKind::Body(b) => Some(self.solid_slots.get(b).map_or_else(
                || crate::selection::EntityRef::new("Bodies", format!("{b:?}")),
                |&i| crate::select_tools::body_selection(i).entity,
            )),
            NodeKind::Occurrence(p) => Some(crate::selection::EntityRef::new(
                "Occurrences",
                format!("{p:?}"),
            )),
            other => crate::manufacturing::browser::entity(other),
        }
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
        self.ctx = Some(ctx.clone());
        self.window_width = f64::from(ctx.content_rect().width());
        self.style(&ctx);
        self.handle_close_request(&ctx);
        self.handle_keys(&ctx);
        let title = self.app.documents.active().map_or_else(
            || "caddywompus".to_owned(),
            |d| format!("{} — caddywompus", d.name()),
        );
        ctx.send_viewport_cmd(egui::ViewportCommand::Title(title));
        let no_frame = egui::Frame::NONE;
        self.chrome.data_panel = self.data_panel.is_some();
        if self.data_panel.is_some() {
            egui::Panel::left("data-panel")
                .exact_size(crate::data_panel::WIDTH)
                .frame(no_frame)
                .resizable(false)
                .show_separator_line(true)
                .show(ui, |ui| self.data_panel_ui(ui));
        }
        egui::Panel::top("application-bar")
            .exact_size(size::APP_BAR)
            .frame(no_frame)
            .show_separator_line(false)
            .show(ui, |ui| self.app_bar(ui));
        let toolbar_height = if self.in_electronics() {
            size::SWITCHER_HEIGHT + 8.
        } else if self.chrome.toolbar {
            size::TOOLBAR
        } else {
            size::SWITCHER_HEIGHT + 22.0
        };
        egui::Panel::top("command-toolbar")
            .exact_size(toolbar_height)
            .frame(no_frame)
            .show_separator_line(false)
            .show(ui, |ui| {
                if self.in_electronics() {
                    self.electronics_bar(ui)
                } else {
                    self.command_toolbar(ui)
                }
            });
        let timeline = !self.in_electronics()
            && !self.in_drawing()
            && self.chrome.timeline_window
            && self
                .app
                .documents
                .active()
                .is_some_and(|d| d.design().design_type() != cw_design::DesignType::Direct);
        if self.in_animation() {
            egui::Panel::bottom("storyboard")
                .exact_size(size::TIMELINE * 3.0)
                .frame(no_frame)
                .show_separator_line(true)
                .show(ui, |ui| self.storyboard_bar(ui));
        } else if timeline {
            egui::Panel::bottom("timeline")
                .exact_size(size::TIMELINE + size::TIMELINE_GAP)
                .frame(no_frame)
                .show_separator_line(false)
                .show(ui, |ui| self.timeline_bar(ui));
        }
        self.text_commands_panel(ui);
        let canvas = egui::CentralPanel::no_frame()
            .show(ui, |ui| {
                if self.in_electronics() {
                    self.electronics_canvas(ui)
                } else if self.in_drawing() {
                    self.drawing_canvas(ui)
                } else {
                    self.canvas(ui)
                }
            })
            .response
            .rect;
        self.grid_dialog_window(&ctx, canvas);
        self.units_dialog_window(&ctx, canvas);
        self.ground_dialog_window(&ctx, canvas);
        self.design_dialog_window(&ctx, canvas);
        self.construction_dialog_window(&ctx, canvas);
        self.inspect_dialog_window(&ctx, canvas);
        self.size_dialog_window(&ctx, canvas);
        self.name_dialog_window(&ctx, canvas);
        self.params_dialog_window(&ctx);
        self.feature_dialog_window(&ctx, canvas);
        self.sketch_edit_window(&ctx, canvas);
        self.body_dialog_window(&ctx, canvas);
        self.sheet_dialog_window(&ctx, canvas);
        self.flat_export_window(&ctx, canvas);
        self.exchange_windows(&ctx, canvas);
        self.in_canvas_windows(&ctx, canvas);
        self.plastic_window(&ctx, canvas);
        self.form_dialog_window(&ctx, canvas);
        self.machining_window(&ctx);
        self.study_window(&ctx);
        self.material_dialog_window(&ctx, canvas);
        self.animation_dialog_window(&ctx, canvas);
        self.animation_tick(&ctx);
        self.menu_dialogs(&ctx, canvas);
        self.rename_dialog(&ctx);
        self.preferences_window(&ctx);
        self.recovery_window(&ctx, &mut DesktopPrompter);
        self.close_prompt_window(&ctx);
        if let Some(wait) = self.recovery_tick(std::time::Instant::now()) {
            ctx.request_repaint_after(wait);
        }
        if let Some(services) = self.services.as_mut() {
            services.idle(&mut self.app.documents);
            if let Some(delay) = cw_addins::javascript::next_timer_delay(&services.manager) {
                ctx.request_repaint_after(delay);
            }
            if self.mcp_capture {
                services.mcp.borrow_mut().state.graphics = None;
                self.mcp_capture = false;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::selection::Selection;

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
    fn opening_a_local_recipe_uses_its_name_and_z_up_only_for_this_document() {
        use crate::camera::SceneOrientation;
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3};
        let directory = tempfile::tempdir().unwrap();
        let path = directory.path().join("bundle.zip");
        let bounds =
            OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2., 2., 2.)
                .unwrap();
        let body = TemporaryBRepManager::get().create_box(&bounds).unwrap();
        let smb = cw_brep::bodies_to_bytes(&[body]).unwrap();
        let mut zip = cw_zip::ArchiveBuilder::new();
        zip.add_file("test.smb", &smb).unwrap();
        zip.add_file("recipe.json",br#"{"features":[{"id":"a","type":"importedBody","data":{"index":0,"color":[1,0.5,0,1]}}],"recipe":[["a"]]}"#).unwrap();
        std::fs::write(&path, zip.to_vec(Default::default()).unwrap()).unwrap();
        let mut shell = Shell::new(Application::start(None));
        shell.app.documents.new_scene = Some(SceneOrientation::y_up());
        let arg = format!(
            "fusion360://command=open&privateInfo=Tinkercad&file=file://{}",
            path.display()
        );
        let launch = cw_platform::launch::Launch::parse(&[arg], false);
        shell.open_launch_files(&launch, &mut NoAnswers);
        let doc = shell.app.documents.active().unwrap();
        assert_eq!(doc.name(), "test");
        assert!(!doc.is_saved());
        assert_eq!(doc.scene, SceneOrientation::z_up());
        assert_eq!(
            shell.app.documents.new_scene,
            Some(SceneOrientation::y_up())
        );
        assert_eq!(doc.design().solid_bodies().len(), 1);
        let appearances = doc.design().solid_body_appearances();
        assert_eq!(appearances[&0], "#ff7f00ff");
        let ([r, g, b], a) = crate::materials::recipe_color(appearances[&0]).unwrap();
        assert!(r > 0.99 && (0.21..0.22).contains(&g) && b < 0.001 && a == 255);
        assert!(matches!(
            doc.render_bodies(&|_, _| true).unwrap()[0].1,
            cw_render::render::trace::material::Material::Opaque(_)
        ));
        std::fs::write(&path, b"bad archive").unwrap();
        shell.open_launch_files(&launch, &mut NoAnswers);
        assert_eq!(shell.app.documents.active().unwrap().name(), "test");
    }

    #[test]
    fn opening_a_design_from_a_launch_url_updates_recent_files() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("test file.c3d");
        let mut app = Application::start(None);
        let id = app.documents.active_id().unwrap();
        assert!(app.save_as(id, &path, "").unwrap());
        drop(app);
        let mut shell = Shell::new(Application::start(None));
        let arg = format!(
            "fusion360://command=open&file=file://{}",
            path.to_string_lossy().replace(' ', "%20")
        );
        let launch = cw_platform::launch::Launch::parse(&["--nologo".into(), arg], false);
        shell.open_launch_files(&launch, &mut NoAnswers);
        assert_eq!(shell.app.recent.entries().last().unwrap().path, path);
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
    fn delete_takes_out_picked_bodies_and_components() {
        use crate::selection::{EntityRef, Selection};
        use cw_design::geometry::{BodyOperation, PrimitiveShape, SketchPlane};
        let mut s = Shell::new(Application::start(None));
        let d = s.app.documents.active_mut().unwrap().design_mut();
        let root = d.root_component_key();
        d.add_new_component(root, cw_design::types::IDENTITY)
            .unwrap();
        for x in ["2 cm", "3 cm"] {
            d.add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &[x, "2 cm", "1 cm"],
                BodyOperation::NewBody.api_value(),
            )
            .unwrap();
        }
        let ctx = egui::Context::default();
        let pick = |s: &mut Shell, wanted: &dyn Fn(&crate::browser::NodeKind) -> bool| {
            let tree = s.browser_tree().unwrap();
            let doc = s.app.documents.active_mut().unwrap();
            let entities = BrowserEntities::new(doc.design());
            let node = tree
                .walk()
                .into_iter()
                .map(|(_, n)| n)
                .find(|n| wanted(&n.kind));
            let entity: EntityRef = entities.resolve(&node.unwrap().kind).unwrap();
            doc.selection.clear();
            doc.selection.add(Selection {
                entity,
                point: None,
            });
        };
        let left = |s: &Shell| {
            let d = s.app.documents.active().unwrap().design();
            let occurrences = d.component_occurrences(d.root_component_key()).unwrap();
            (d.solid_bodies().len(), occurrences.len())
        };
        assert_eq!(left(&s), (2, 1));
        pick(&mut s, &|k| matches!(k, crate::browser::NodeKind::Body(_)));
        s.run_command("FusionDeleteCommand", "", &mut NoAnswers);
        assert_eq!((left(&s), s.status.as_str()), ((1, 1), ""));
        pick(&mut s, &|k| {
            matches!(k, crate::browser::NodeKind::Occurrence(_))
        });
        s.run_command("FusionDeleteCommand", "", &mut NoAnswers);
        assert_eq!((left(&s), s.status.as_str()), ((1, 0), ""));
        s.app.undo().unwrap();
        assert_eq!(left(&s), (1, 1));
        drop(ctx);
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
            Some(NATIVE_WORKSPACES[5].0)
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
