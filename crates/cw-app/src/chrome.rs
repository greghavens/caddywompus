//! The window chrome around the canvas, laid out as the reference draws it
//! (core-app-ui.md Appendix A): the 32 px application bar with the quick-access toolbars and
//! the document tabs, the command toolbar with the workspace switcher, the toolbar tabs and
//! the panel row, and the 50 px timeline at the bottom. The canvas and what floats over it
//! are in [`crate::canvas`].

use std::sync::Arc;

use eframe::egui::{
    self, Align2, Color32, FontFamily, FontId, Pos2, Rect, Sense, Stroke, Ui, pos2, vec2,
};

use crate::documents::DocId;
use crate::icons::{self, Icon};
use crate::labels::{label, menu_label};
use crate::selection::Selection;
use crate::shell::{DesktopPrompter, Shell, design_mode, timeline_entity_id};
use crate::theme::{self, Palette, Theme, font, size};
use crate::timeline::{self, Action};
use crate::toolbars::{ToolbarControl, ToolbarControls};
use crate::viewport::{self, Modifiers};

/// The design-family workspaces: the switcher puts no separator before them.
pub const DESIGN_FAMILY: [&str; 8] = [
    "TSplineEnvironment",
    "FusionSolidEnvironment",
    "FusionSheetMetalEnvironment",
    "MeshEnvironment",
    "SimplifyWMEnv",
    "EditModelWMEnv",
    "SimCompareEnvironment",
    "ExploreEnvironment",
];

/// The workspace switcher's entries for a design, in the reference order.
pub const SWITCHER_ORDER: [&str; 7] = [
    "FusionSolidEnvironment",
    "GenerativeEnvironment",
    "FusionRenderEnvironment",
    "Publisher3DEnvironment",
    "SimulationEnvironment",
    "CAMEnvironment",
    DRAWING_WORKSPACE,
];

/// The Drawing workspace: in the switcher it opens a sub-menu of drawing sources.
pub const DRAWING_WORKSPACE: &str = "FusionDocumentationEnvironment";

/// The Drawing entry's sub-menu commands.
pub const DRAWING_FROM: &[&str] = &[
    "NewFusionDrawingDocumentCommand",
    "PublisherNewDrawingDocumentCommand",
];

/// The bold font family.
pub const BOLD: &str = "bold";

/// The quick-access items a design document shows, left side.
pub const QAT_SHOWN: [&str; 6] = [
    "ShowFusionHomeCmd",
    "DashboardModeSwitchCommand",
    "FileSubMenuCommand",
    "PLM360SaveCommand",
    "UndoDropDown",
    "RedoDropDown",
];

/// The quick-access items shown on the right side.
pub const QAT_RIGHT_SHOWN: [&str; 5] = [
    "ConnectivityStatusCommand",
    "CloudStatusCommand",
    "NotificationCenterCommand",
    "HelpGroupCommand",
    "UserDisplayNameCommand",
];

/// The commands that need the vendor's cloud services: they show, and report that they are
/// not available, as the reference does when it is offline.
pub const CLOUD_COMMANDS: [&str; 33] = [
    "ShowFusionHomeCmd",
    "UploadCommand",
    "PLM360SaveAsLatestOnQATCommand",
    "AdvanceToLatestCmd",
    "CreateVersionCommand",
    "SimpleSharingPublicLinkCommand",
    "PLM360OpenDetailsCommand",
    "ConnectivityStatusCommand",
    "CloudStatusCommand",
    "NotificationCenterCommand",
    "ShareFeedbackCommand",
    "ForumCommand",
    "SubmitAnIdeaCommand",
    "BlogCommand",
    "HelpCommand",
    "LearningAndTutorialsCommand",
    "APIHelpCommand",
    "AAChatCommand",
    "UpdateNowCommand",
    "WhatsNewCommand",
    "ReleaseNotesCommand",
    "PIMAssignItemNumberCmd",
    "PIMECOReleaseCmd",
    "PIMGoToChangeOrderCmd",
    "PIMGoToDashboardCmd",
    "PIMGoToItemDetailsCmd",
    "PIMQuickReleaseCmd",
    "TaskManagementCreateTaskCmd",
    "TaskManagementOpenTasksCmd",
    "TaskManagementRelatedTasksCmd",
    "InsertMcMasterCarrComponentCommand",
    "DrawingShowChangeAwarenessToolbarCmd",
    "FusionDocShowHistoryForDrawingToolbarCommand",
];

/// Licence, entitlement and sign-in items: never shown, since every command, workspace
/// and tab is available to every user without signing in.
pub const NEVER_SHOWN: [&str; 12] = [
    "BasicAccessCommand",
    "HealthStatusCommand",
    "TryToBuyCommand",
    "RequestTrialCommand",
    "FeaturePacksCommand",
    "SubscriptionCommand",
    "SubscribeNowCommand",
    "QontextLogoutCommand",
    "UserHubsCommand",
    "GoToMyAccountCommand",
    "GoToMyProfileCommand",
    "MyCloudCommand",
];

/// What floats over the canvas and which bars show, with the canvas environment.
#[allow(clippy::struct_excessive_bools)]
#[derive(Clone, Debug, PartialEq)]
pub struct Chrome {
    /// The view cube.
    pub view_cube: bool,
    /// The browser.
    pub browser: bool,
    /// The comments bar.
    pub comments: bool,
    /// The command dialog palette.
    pub command_palette: bool,
    /// The text commands palette.
    pub text_commands: bool,
    /// The navigation bar.
    pub nav_bar: bool,
    /// The command toolbar.
    pub toolbar: bool,
    /// The performance overlay.
    pub performance_overlay: bool,
    /// Full screen.
    pub full_screen: bool,
    /// The canvas environment id; empty follows the theme.
    pub environment: String,
    /// The browser size.
    pub browser_size: egui::Vec2,
    /// The browser is collapsed to its button.
    pub browser_collapsed: bool,
    /// The browser shows its title bar only.
    pub browser_minimised: bool,
    /// The marking menu, open at this point.
    pub marking: Option<Pos2>,
    /// The navigation mode the left button drives (from the navigation bar).
    pub nav_mode: Option<NavMode>,
    /// Free orbit was the last orbit used on the navigation bar.
    pub free_orbit: bool,
    /// Zoom Window was the last fit command used on the navigation bar.
    pub zoom_window: bool,
    /// The view cube's current opacity.
    pub view_cube_opacity: f32,
    /// The last command run from a toolbar, menu or the marking menu (for Repeat).
    pub last_command: Option<String>,
    /// Components can be dragged in the canvas.
    pub component_drag: bool,
    /// The timeline shows.
    pub timeline_window: bool,
    /// Zoom Window View (General preferences).
    pub zoom_window_view: bool,
    /// The timeline hides inactive features.
    pub hide_inactive_features: bool,
    /// The timeline shows component colour swatches.
    pub component_color_swatch: bool,
    /// How many recovered documents wait (File → Open Recovered Documents shows them).
    pub recovered: usize,
    /// Whether the Data Panel is open.
    pub data_panel: bool,
    /// The theme the style was last set for.
    pub(crate) styled: Option<Theme>,
}

impl Default for Chrome {
    fn default() -> Self {
        Self {
            recovered: 0,
            data_panel: false,
            view_cube: true,
            browser: true,
            comments: true,
            command_palette: true,
            text_commands: false,
            nav_bar: true,
            toolbar: true,
            performance_overlay: false,
            full_screen: false,
            environment: String::new(),
            browser_size: vec2(size::BROWSER_WIDTH, size::BROWSER_HEIGHT),
            browser_collapsed: false,
            browser_minimised: false,
            marking: None,
            nav_mode: None,
            free_orbit: false,
            zoom_window: false,
            view_cube_opacity: theme::view_cube::IDLE_OPACITY,
            last_command: None,
            component_drag: true,
            timeline_window: true,
            zoom_window_view: true,
            hide_inactive_features: true,
            component_color_swatch: false,
            styled: None,
        }
    }
}

/// A navigation mode chosen on the navigation bar: the left button drives it until Esc.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NavMode {
    /// Orbit (constrained or free).
    Orbit,
    /// Pan.
    Pan,
    /// Zoom.
    Zoom,
    /// Zoom to a dragged window.
    ZoomWindow,
}

impl Chrome {
    /// The flag a `Hide…`/`Show…` command pair controls.
    pub fn flag_mut(&mut self, name: &str) -> Option<&mut bool> {
        Some(match name {
            "ViewCube" => &mut self.view_cube,
            "Browser" => &mut self.browser,
            "ActivityFeed" => &mut self.comments,
            "CommandPalette" => &mut self.command_palette,
            "TextCommands" => &mut self.text_commands,
            "NavigationToolbar" => &mut self.nav_bar,
            "CommandToolbar" => &mut self.toolbar,
            "PerformanceOverlay" => &mut self.performance_overlay,
            _ => return None,
        })
    }

    /// Whether a menu shows the item `id`: of each Hide/Show pair only the one that applies.
    #[must_use]
    pub fn is_item_shown(&self, id: &str) -> bool {
        if NEVER_SHOWN.contains(&id) {
            return false;
        }
        let mut probe = self.clone();
        if let Some(name) = id
            .strip_prefix("Hide")
            .and_then(|n| n.strip_suffix("Command"))
            && let Some(f) = probe.flag_mut(name)
        {
            return *f;
        }
        if let Some(name) = id
            .strip_prefix("Show")
            .and_then(|n| n.strip_suffix("Command"))
            && let Some(f) = probe.flag_mut(name)
        {
            return !*f;
        }
        match id {
            "DashboardModeCloseCommand" => self.data_panel,
            "DashboardModeOpenCommand" => !self.data_panel,
            "ShowWorkspaceFullScreenCommand" => !self.full_screen,
            "ShowWorkspaceNormalCommand" => self.full_screen,
            // Shown only while recovered documents wait.
            "NotifyAutoSaveFilesCommand" => self.recovered > 0,
            // A drawing's print command.
            "FusionDrawingPrintCommand" => false,
            _ => true,
        }
    }

    /// Runs a chrome command (show and hide, layout reset, full screen). Returns whether
    /// `id` is one.
    pub fn run(&mut self, id: &str, ctx: Option<&egui::Context>) -> bool {
        for (prefix, on) in [("Hide", false), ("Show", true)] {
            if let Some(name) = id
                .strip_prefix(prefix)
                .and_then(|n| n.strip_suffix("Command"))
                && let Some(f) = self.flag_mut(name)
            {
                *f = on;
                return true;
            }
        }
        match id {
            "ResetToDefaultLayoutCommand" => {
                let keep = (
                    self.environment.clone(),
                    self.last_command.clone(),
                    self.styled,
                );
                *self = Self::default();
                (self.environment, self.last_command, self.styled) = keep;
            }
            "ShowWorkspaceFullScreenCommand" | "ShowWorkspaceNormalCommand" => {
                self.full_screen = id == "ShowWorkspaceFullScreenCommand";
                if let Some(ctx) = ctx {
                    ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(self.full_screen));
                }
            }
            _ => return false,
        }
        true
    }
}

/// Every chrome command id the router passes to [`Chrome::run`].
#[must_use]
pub fn is_chrome_command(id: &str) -> bool {
    Chrome::default().clone().run(id, None)
}

// ------------------------------------------------------------------ fonts and visuals

fn system_font(family: &str, style: &str) -> Option<Vec<u8>> {
    let out = std::process::Command::new("fc-match")
        .arg("-f")
        .arg("%{family}\n%{file}")
        .arg(format!("{family}:style={style}"))
        .output()
        .ok()?;
    let text = String::from_utf8(out.stdout).ok()?;
    let (families, file) = text.split_once('\n')?;
    if !families.split(',').any(|f| f.trim() == family) {
        return None;
    }
    let file = file.trim();
    if !(file.ends_with(".ttf") || file.ends_with(".otf")) {
        return None;
    }
    std::fs::read(file).ok()
}

/// The fonts: the first free family found on the system (Open Sans, then Noto Sans) ahead
/// of egui's own, and a bold family.
#[must_use]
pub fn font_definitions() -> egui::FontDefinitions {
    let mut defs = egui::FontDefinitions::default();
    let found = theme::FONT_FAMILIES
        .iter()
        .find_map(|f| system_font(f, "Regular").map(|regular| (regular, system_font(f, "Bold"))));
    let mut bold = defs
        .families
        .get(&FontFamily::Proportional)
        .cloned()
        .unwrap_or_default();
    if let Some((regular, heavy)) = found {
        defs.font_data
            .insert("ui".into(), Arc::new(egui::FontData::from_owned(regular)));
        if let Some(list) = defs.families.get_mut(&FontFamily::Proportional) {
            list.insert(0, "ui".into());
        }
        if let Some(heavy) = heavy {
            defs.font_data.insert(
                "ui-bold".into(),
                Arc::new(egui::FontData::from_owned(heavy)),
            );
            bold.insert(0, "ui-bold".into());
        } else {
            bold.insert(0, "ui".into());
        }
    }
    defs.families.insert(FontFamily::Name(BOLD.into()), bold);
    defs
}

/// The egui visuals of a palette.
#[must_use]
pub fn visuals(pal: &Palette, dark: bool) -> egui::Visuals {
    let mut v = if dark {
        egui::Visuals::dark()
    } else {
        egui::Visuals::light()
    };
    v.override_text_color = Some(pal.text);
    v.panel_fill = pal.surface_200;
    v.window_fill = pal.surface_100;
    v.window_stroke = Stroke::new(1.0, pal.palette_border());
    v.extreme_bg_color = pal.surface_100;
    v.faint_bg_color = pal.surface_250;
    v.window_corner_radius = egui::CornerRadius::ZERO;
    v.menu_corner_radius = egui::CornerRadius::ZERO;
    v.selection.bg_fill = theme::over(pal.surface_100, pal.selected_border);
    v.selection.stroke = Stroke::new(1.0, pal.accent);
    v.hyperlink_color = pal.accent;
    for w in [
        &mut v.widgets.noninteractive,
        &mut v.widgets.inactive,
        &mut v.widgets.hovered,
        &mut v.widgets.active,
        &mut v.widgets.open,
    ] {
        w.corner_radius = egui::CornerRadius::same(2);
        w.fg_stroke = Stroke::new(1.0, pal.text);
        w.expansion = 0.0;
    }
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, pal.divider_light);
    v.widgets.noninteractive.bg_fill = pal.surface_100;
    v.widgets.inactive.bg_fill = pal.surface_100;
    v.widgets.inactive.weak_bg_fill = pal.surface_100;
    v.widgets.inactive.bg_stroke = Stroke::new(1.0, pal.switcher_outline);
    v.widgets.hovered.bg_fill = theme::over(pal.surface_100, pal.hover);
    v.widgets.hovered.weak_bg_fill = theme::over(pal.surface_100, pal.hover);
    v.widgets.hovered.bg_stroke = Stroke::new(1.0, pal.switcher_outline_hover);
    v.widgets.active.bg_fill = theme::over(pal.surface_100, pal.selected_border);
    v.widgets.active.weak_bg_fill = theme::over(pal.surface_100, pal.selected_border);
    v.widgets.active.bg_stroke = Stroke::new(1.0, pal.accent);
    v.widgets.open.weak_bg_fill = theme::over(pal.surface_100, pal.hover);
    v
}

fn bold(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(BOLD.into()))
}

fn text_width(ui: &Ui, text: &str, font: &FontId) -> f32 {
    ui.fonts_mut(|f| {
        f.layout_no_wrap(text.to_owned(), font.clone(), Color32::WHITE)
            .size()
            .x
    })
}

/// Something the user asked for while a frame was drawn; applied after drawing.
#[derive(Clone, Debug, PartialEq)]
pub enum Act {
    /// Run a command with an argument.
    Run(String, String),
    /// Switch workspace.
    Workspace(String),
    /// Select a toolbar tab of a workspace.
    Tab(String, String),
    /// Make a document active.
    ActivateDoc(DocId),
    /// Close a document.
    CloseDoc(DocId),
    /// Undo this many steps.
    UndoSteps(usize),
    /// A timeline action.
    Timeline(Action),
    /// Start renaming a timeline item.
    StartRename(cw_design::EntryKey, String),
    /// Select a timeline item.
    PickItem(String, Modifiers),
    /// Set a chrome setting.
    Flag(Flag, bool),
}

/// A chrome setting a menu check box sets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flag {
    /// The timeline hides inactive features.
    HideInactiveFeatures,
    /// The timeline shows component colour swatches.
    ComponentColorSwatch,
}

impl Shell {
    /// The theme in use: the preference, with Match Device Theme following the desktop
    /// (light when the desktop does not say).
    #[must_use]
    pub fn theme(&self, ctx: &egui::Context) -> Theme {
        let desktop_dark = ctx.system_theme().is_some_and(|t| t == egui::Theme::Dark);
        Theme::from_preference(
            self.app
                .preferences
                .general
                .active_user_interface_theme(desktop_dark),
        )
    }

    /// Sets fonts and visuals for the theme in use.
    pub(crate) fn style(&mut self, ctx: &egui::Context) {
        let theme = self.theme(ctx);
        self.pal = Palette::of(theme);
        if self.chrome.styled == Some(theme) {
            return;
        }
        if self.chrome.styled.is_none() {
            ctx.set_fonts(font_definitions());
        }
        self.chrome.styled = Some(theme);
        let egui_theme = if theme.is_dark() {
            egui::Theme::Dark
        } else {
            egui::Theme::Light
        };
        ctx.set_theme(egui_theme);
        let pal = self.pal;
        ctx.style_mut_of(egui_theme, |s| {
            s.visuals = visuals(&pal, theme.is_dark());
            use egui::TextStyle as T;
            s.text_styles = [
                (T::Small, FontId::proportional(font::CAPTION)),
                (T::Body, FontId::proportional(font::BODY)),
                (T::Button, FontId::proportional(font::BUTTON)),
                (T::Heading, FontId::proportional(font::MESSAGE_TITLE)),
                (T::Monospace, FontId::monospace(font::BODY)),
            ]
            .into();
            s.spacing.button_padding = vec2(8.0, 4.0);
            s.spacing.item_spacing = vec2(8.0, 4.0);
            s.spacing.menu_margin = egui::Margin::same(4);
            s.spacing.interact_size.y = 24.0;
        });
    }

    /// Applies what a frame asked for.
    pub(crate) fn apply(&mut self, acts: Vec<Act>) {
        for a in acts {
            match a {
                Act::Run(id, arg) => {
                    if !matches!(id.as_str(), "UndoCommand" | "RedoCommand") {
                        self.chrome.last_command = Some(id.clone());
                    }
                    self.run_command(&id, &arg, &mut DesktopPrompter);
                }
                Act::Workspace(ws) => {
                    if self.in_drawing()
                        && ws != DRAWING_WORKSPACE
                        && let Some(source) = self
                            .app
                            .documents
                            .active()
                            .and_then(|d| d.drawing.as_ref()?.source)
                        && self.app.documents.activate(source).is_ok()
                    {
                        self.app.sync_workspace();
                    }
                    if ws == "GenerativeEnvironment" {
                        self.status = format!("{} needs the vendor's cloud service", label(&ws));
                        continue;
                    }
                    if self.app.layout.workspace(&ws).is_none() {
                        self.status = format!("The {} workspace is not available yet", label(&ws));
                        continue;
                    }
                    let r = self.app.activate_workspace(&ws);
                    self.report_result("Workspace", r);
                }
                Act::Tab(ws, tab) => {
                    self.tab.insert(ws, tab);
                }
                Act::ActivateDoc(id) => {
                    let _ = self.app.documents.activate(id);
                    self.app.sync_workspace();
                }
                Act::CloseDoc(id) => {
                    self.request_close(id);
                }
                Act::UndoSteps(n) => {
                    if self.before_command("UndoCommand") {
                        continue;
                    }
                    for _ in 0..n {
                        let r = self.app.undo();
                        if self.report_result("Undo", r) != Some(true) {
                            break;
                        }
                    }
                }
                Act::Timeline(action) => {
                    // The timeline is not worked on while an edit has it rolled.
                    self.complete_feature_edit();
                    if !matches!(action, Action::Rename(..) | Action::Collapse(..)) {
                        self.leave_sketch();
                    }
                    if let Action::Delete(key) = action {
                        self.delete_timeline_item(key);
                    } else if let Some(doc) = self.app.documents.active_mut() {
                        let r = timeline::apply(doc.design_mut(), &action);
                        self.report_result("Timeline", r);
                    }
                }
                Act::StartRename(key, name) => self.renaming = Some((key, name)),
                Act::Flag(Flag::HideInactiveFeatures, on) => {
                    self.chrome.hide_inactive_features = on
                }
                Act::Flag(Flag::ComponentColorSwatch, on) => {
                    self.chrome.component_color_swatch = on
                }
                Act::PickItem(id, m) => {
                    if let Some(doc) = self.app.documents.active_mut() {
                        viewport::click(
                            &mut doc.selection,
                            Some(Selection::new(
                                crate::selection::EntityRef::new("Features", id),
                                None,
                            )),
                            m,
                        );
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------ menus

    /// Draws a list of controls as menu items, with sub-menus for drop-downs.
    pub(crate) fn controls_menu(
        &self,
        ui: &mut Ui,
        controls: &ToolbarControls,
        acts: &mut Vec<Act>,
    ) {
        let mut last_was_separator = true;
        let shown: Vec<&ToolbarControl> = controls
            .iter()
            .filter(|c| c.is_visible() && self.chrome.is_item_shown(c.id()))
            .collect();
        for (i, c) in shown.iter().enumerate() {
            match c {
                ToolbarControl::Separator { .. } => {
                    // No separator first, last or twice in a row.
                    let more = shown[i + 1..]
                        .iter()
                        .any(|n| !matches!(n, ToolbarControl::Separator { .. }));
                    if !last_was_separator && more {
                        ui.separator();
                        last_was_separator = true;
                    }
                }
                ToolbarControl::Command { id, .. } => {
                    if ui.button(self.item_text(id)).clicked() {
                        acts.push(Act::Run(id.clone(), String::new()));
                    }
                    last_was_separator = false;
                }
                ToolbarControl::SplitButton {
                    default_definition,
                    additional_definitions,
                    ..
                } => {
                    for id in std::iter::once(default_definition).chain(additional_definitions) {
                        if ui.button(menu_label(id)).clicked() {
                            acts.push(Act::Run(id.clone(), String::new()));
                        }
                    }
                    last_was_separator = false;
                }
                ToolbarControl::DropDown {
                    id, name, controls, ..
                } => {
                    let text = if name.is_empty() {
                        menu_label(id)
                    } else {
                        name.clone()
                    };
                    if controls.count() == 0 {
                        ui.menu_button(text, |ui| self.runtime_menu(ui, id, acts));
                    } else {
                        ui.menu_button(text, |ui| self.controls_menu(ui, controls, acts));
                    }
                    last_was_separator = false;
                }
            }
        }
    }

    /// A menu item's text, with its count filled in.
    pub(crate) fn item_text(&self, id: &str) -> String {
        let text = menu_label(id);
        if id == "NotifyAutoSaveFilesCommand" {
            text.replace("%1%", &self.chrome.recovered.to_string())
        } else {
            text
        }
    }

    /// A drop-down whose items the application builds when it opens.
    pub(crate) fn runtime_menu(&self, ui: &mut Ui, id: &str, acts: &mut Vec<Act>) {
        let items = crate::canvas::runtime_items(self, id);
        if items.is_empty() {
            ui.add_enabled(false, egui::Button::new(menu_label(id)));
        }
        for item in items {
            match item {
                crate::canvas::MenuItem::Separator => {
                    ui.separator();
                }
                crate::canvas::MenuItem::Header(text) => {
                    ui.add_enabled(false, egui::Label::new(text));
                }
                crate::canvas::MenuItem::Item {
                    text,
                    command,
                    argument,
                    checked,
                    enabled,
                } => {
                    let r = match checked {
                        Some(on) => ui.add_enabled(enabled, egui::Checkbox::new(&mut { on }, text)),
                        None => ui.add_enabled(enabled, egui::Button::new(text)),
                    };
                    if r.clicked() {
                        acts.push(Act::Run(command, argument));
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------ application bar

    fn qat_width(c: &ToolbarControl) -> f32 {
        match c {
            ToolbarControl::DropDown { .. } => size::QAT_CELL - 4.0 + size::QAT_ARROW,
            _ => size::QAT_CELL - 4.0,
        }
    }

    fn qat_icon(id: &str) -> Icon {
        match id {
            "ShowFusionHomeCmd" => Icon::Home,
            "DashboardModeSwitchCommand" => Icon::DataPanel,
            "FileSubMenuCommand" => Icon::File,
            "OpenDocumentCommand" => Icon::Open,
            "UndoDropDown" => Icon::Undo,
            "RedoDropDown" => Icon::Redo,
            "ConnectivityStatusCommand" => Icon::Offline,
            "CloudStatusCommand" => Icon::Jobs,
            "NotificationCenterCommand" => Icon::Bell,
            "HelpGroupCommand" => Icon::Help,
            "UserDisplayNameCommand" => Icon::User,
            _ => Icon::Save,
        }
    }

    /// One quick-access item at `x`; returns the x after it.
    fn qat_item(
        &self,
        ui: &mut Ui,
        c: &ToolbarControl,
        x: f32,
        bar: Rect,
        acts: &mut Vec<Act>,
    ) -> f32 {
        let pal = self.pal;
        let w = Self::qat_width(c);
        let rect = Rect::from_min_size(pos2(x, bar.top()), vec2(w, size::APP_BAR));
        let id = c.id().to_owned();
        let resp = ui
            .interact(rect, ui.scope_id().with(("qat", &id)), Sense::click())
            .on_hover_text(label(&id));
        if resp.hovered() {
            ui.painter()
                .rect_filled(rect.shrink2(vec2(0.0, 4.0)), 2.0, pal.hover);
        }
        let icon_rect = Rect::from_center_size(
            pos2(rect.left() + (size::QAT_CELL - 4.0) / 2.0, rect.center().y),
            vec2(size::QAT_ICON, size::QAT_ICON),
        );
        let undo_redo = matches!(id.as_str(), "UndoDropDown" | "RedoDropDown");
        let enabled = match id.as_str() {
            "UndoDropDown" => self
                .app
                .documents
                .active()
                .and_then(|d| d.undo_label())
                .is_some(),
            "RedoDropDown" => self
                .app
                .documents
                .active()
                .and_then(|d| d.redo_label())
                .is_some(),
            _ => true,
        };
        let color = if enabled { pal.icon } else { pal.disabled };
        icons::paint(ui.painter(), icon_rect, Self::qat_icon(&id), color);
        if let ToolbarControl::DropDown { controls, .. } = c {
            let arrow = Rect::from_min_size(
                pos2(rect.right() - size::QAT_ARROW - 2.0, rect.center().y - 5.0),
                vec2(10.0, 10.0),
            );
            icons::paint(ui.painter(), arrow, Icon::DropArrow, color);
            let split_x = rect.right() - size::QAT_ARROW - 2.0;
            let on_arrow = resp.interact_pointer_pos().is_some_and(|p| p.x >= split_x);
            if undo_redo && resp.clicked() && !on_arrow && enabled {
                let cmd = if id == "UndoDropDown" {
                    "UndoCommand"
                } else {
                    "RedoCommand"
                };
                acts.push(Act::Run(cmd.to_owned(), String::new()));
            }
            let open_menu = !undo_redo || on_arrow;
            if open_menu && resp.clicked() {
                egui::Popup::toggle_id(ui.ctx(), resp.id.with("menu"));
            }
            egui::Popup::menu(&resp)
                .id(resp.id.with("menu"))
                .open_memory(None)
                .show(|ui| {
                    if undo_redo {
                        self.undo_list(ui, id == "UndoDropDown", acts);
                    } else {
                        self.controls_menu(ui, controls, acts);
                    }
                });
        } else if resp.clicked() {
            acts.push(Act::Run(id, String::new()));
        }
        rect.right()
    }

    /// Undo Multiple / Redo Multiple: the steps, latest first.
    fn undo_list(&self, ui: &mut Ui, undo: bool, acts: &mut Vec<Act>) {
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        if let Some(form) = &doc.form {
            if let Some(label) = form.history_label(undo)
                && ui.button(label).clicked()
            {
                acts.push(Act::Run(
                    if undo { "UndoCommand" } else { "RedoCommand" }.to_owned(),
                    String::new(),
                ));
            }
        } else if undo {
            let labels = doc.design().undo_labels();
            for (n, l) in labels.iter().rev().enumerate() {
                if ui.button(l).clicked() {
                    acts.push(Act::UndoSteps(n + 1));
                }
            }
        } else if let Some(l) = doc.redo_label()
            && ui.button(l).clicked()
        {
            acts.push(Act::Run("RedoCommand".to_owned(), String::new()));
        }
    }

    /// The application bar: quick-access toolbar, document tabs, right-hand toolbar.
    pub(crate) fn app_bar(&mut self, ui: &mut Ui) {
        let pal = self.pal;
        let bar = ui.max_rect();
        ui.painter().rect_filled(bar, 0.0, pal.surface_300);
        let mut acts = Vec::new();
        let mut x = bar.left() + size::QAT_LEFT;
        let left: Vec<ToolbarControl> = self
            .app
            .layout
            .toolbar("QAT")
            .map(|t| {
                t.controls
                    .iter()
                    .filter(|c| QAT_SHOWN.contains(&c.id()))
                    .cloned()
                    .collect()
            })
            .unwrap_or_default();
        for c in &left {
            x = self.qat_item(ui, c, x, bar, &mut acts);
        }
        let right: Vec<ToolbarControl> = self
            .app
            .layout
            .toolbar("QATRight")
            .map(|t| {
                t.controls
                    .iter()
                    .filter(|c| QAT_RIGHT_SHOWN.contains(&c.id()))
                    .cloned()
                    .collect()
            })
            .unwrap_or_default();
        let right_width: f32 = right.iter().map(Self::qat_width).sum();
        let right_start = bar.right() - size::QAT_LEFT - right_width;
        self.document_tabs(
            ui,
            x + size::QAT_LEFT,
            right_start - size::QAT_LEFT,
            bar,
            &mut acts,
        );
        let mut rx = right_start;
        for c in &right {
            rx = self.qat_item(ui, c, rx, bar, &mut acts);
        }
        self.apply(acts);
    }

    fn document_tabs(&self, ui: &mut Ui, x0: f32, x1: f32, bar: Rect, acts: &mut Vec<Act>) {
        let pal = self.pal;
        let docs: Vec<(DocId, String)> = self
            .app
            .documents
            .iter()
            .map(|d| (d.id(), d.name().to_owned()))
            .collect();
        let active = self.app.documents.active_id();
        let room = (x1 - x0 - size::NEW_TAB_ROOM).max(0.0);
        #[allow(clippy::cast_precision_loss)]
        let n = docs.len().max(1) as f32;
        let width = (room / n).max(size::DOC_TAB_MIN_WIDTH);
        // The tabs that fit; the rest go behind the overflow button.
        let fit = if width * n <= room {
            docs.len()
        } else {
            // Truncation keeps whole tabs.
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let k = ((room - size::TAB_OVERFLOW) / width).floor().max(1.0) as usize;
            k.min(docs.len())
        };
        let font = FontId::proportional(font::BODY);
        let mut x = x0;
        for (doc, name) in docs.iter().take(fit) {
            let rect = Rect::from_min_size(
                pos2(x, bar.top() + size::DOC_TAB_TOP),
                vec2(width, size::DOC_TAB_HEIGHT),
            );
            let resp = ui.interact(rect, ui.scope_id().with(("doc", doc)), Sense::click());
            let is_active = Some(*doc) == active;
            let fill = if is_active {
                pal.surface_200
            } else if resp.hovered() {
                pal.tab_hover()
            } else {
                pal.surface_300
            };
            ui.painter().rect_filled(rect, 0.0, fill);
            let icon = Rect::from_min_size(
                pos2(rect.left() + 8.0, rect.center().y - 8.0),
                vec2(16.0, 16.0),
            );
            icons::paint(ui.painter(), icon, Icon::Design, pal.icon);
            ui.painter().text(
                rect.center(),
                Align2::CENTER_CENTER,
                name,
                font.clone(),
                pal.text,
            );
            let close = Rect::from_min_size(
                pos2(rect.right() - 24.0, rect.center().y - 8.0),
                vec2(16.0, 16.0),
            );
            let close_resp = ui.interact(close, ui.scope_id().with(("close", doc)), Sense::click());
            icons::paint(ui.painter(), close, Icon::Close, pal.icon);
            if close_resp.clicked() {
                acts.push(Act::CloseDoc(*doc));
            } else if resp.clicked() && !is_active {
                acts.push(Act::ActivateDoc(*doc));
            }
            x = rect.right();
        }
        if fit < docs.len() {
            let rect = Rect::from_min_size(
                pos2(x, bar.top() + 4.0),
                vec2(size::TAB_OVERFLOW, size::APP_BAR - 8.0),
            );
            let resp = ui.interact(rect, ui.scope_id().with("overflow"), Sense::click());
            icons::paint(
                ui.painter(),
                icons::centred(rect, 16.0),
                Icon::DropArrow,
                pal.icon,
            );
            egui::Popup::menu(&resp).show(|ui| {
                for (doc, name) in docs.iter().skip(fit) {
                    if ui.button(name).clicked() {
                        acts.push(Act::ActivateDoc(*doc));
                    }
                }
            });
            x = rect.right();
        }
        let plus = Rect::from_min_size(
            pos2(x + 2.0, bar.top() + 4.0),
            vec2(size::NEW_TAB_WIDTH, size::APP_BAR - 8.0),
        );
        let resp = ui
            .interact(plus, ui.scope_id().with("newtab"), Sense::click())
            .on_hover_text(label("NewDocumentCommand"));
        if resp.hovered() {
            ui.painter().rect_filled(plus, 2.0, pal.hover);
        }
        icons::paint(
            ui.painter(),
            icons::centred(plus, 16.0),
            Icon::Plus,
            pal.icon,
        );
        if resp.clicked() {
            acts.push(Act::Run("NewDocumentCommand".to_owned(), String::new()));
        }
    }

    // ------------------------------------------------------------------ command toolbar

    /// The workspace switcher's entries for a design: (workspace or command id, shown in
    /// the list).
    #[must_use]
    pub fn workspace_entries() -> Vec<&'static str> {
        SWITCHER_ORDER.to_vec()
    }

    /// The command toolbar: workspace switcher, toolbar tabs and the selected tab's panels.
    pub(crate) fn command_toolbar(&mut self, ui: &mut Ui) {
        let pal = self.pal;
        let bar = ui.max_rect();
        ui.painter().rect_filled(bar, 0.0, pal.surface_200);
        let mut acts = Vec::new();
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
        // The workspace switcher.
        let sw = Rect::from_min_size(
            pos2(
                bar.left() + size::QAT_LEFT,
                bar.top() + (size::TOOLBAR - size::SWITCHER_HEIGHT) / 2.0,
            ),
            vec2(size::SWITCHER_WIDTH, size::SWITCHER_HEIGHT),
        );
        let resp = ui.interact(sw, ui.scope_id().with("switcher"), Sense::click());
        let outline = if resp.hovered() {
            pal.switcher_outline_hover
        } else {
            pal.switcher_outline
        };
        ui.painter()
            .rect_stroke(sw, 2.0, Stroke::new(1.0, outline), egui::StrokeKind::Inside);
        let ws_name = self
            .app
            .layout
            .workspace(&active_ws)
            .map_or_else(|| label(&active_ws), |w| label_or(&w.id, &w.name));
        icons::paint_command(
            ui.painter(),
            Rect::from_min_size(pos2(sw.center().x - 16.0, sw.top() + 6.0), vec2(32.0, 32.0)),
            &ws_name,
            pal.icon,
        );
        ui.painter().text(
            pos2(sw.center().x, sw.bottom() - 12.0),
            Align2::CENTER_CENTER,
            format!("{} \u{25BE}", ws_name.to_uppercase()),
            FontId::proportional(font::BODY),
            pal.text,
        );
        egui::Popup::menu(&resp).show(|ui| {
            for (i, ws) in Self::workspace_entries().into_iter().enumerate() {
                // Every workspace outside the design family has a separator before it.
                if i > 0 && !DESIGN_FAMILY.contains(&ws) {
                    ui.separator();
                }
                if ws == DRAWING_WORKSPACE {
                    ui.menu_button(label(ws), |ui| {
                        for cmd in DRAWING_FROM {
                            if ui.button(menu_label(cmd)).clicked() {
                                acts.push(Act::Run((*cmd).to_owned(), String::new()));
                            }
                        }
                    });
                    continue;
                }
                if ui.selectable_label(ws == active_ws, label(ws)).clicked() {
                    acts.push(Act::Workspace(ws.to_owned()));
                }
            }
        });
        if !self.chrome.toolbar {
            self.apply(acts);
            return;
        }
        // The tabs.
        let in_flat = self.in_flat_pattern();
        let tabs: Vec<String> = if in_flat {
            self.app
                .layout
                .all_tabs()
                .iter()
                .filter(|tab| {
                    tab.asset == "FlatPatternAssetType"
                        && tab.contextual_finish_id == crate::sheet_metal::FINISH
                })
                .map(|t| t.id.clone())
                .collect()
        } else {
            self.app
                .layout
                .shown_tabs(&active_ws, Some(&active_ws), &mode, &|id| {
                    (id == "SketchStop" && self.sketch.is_some())
                        || (id == crate::modeling::forms::FINISH && self.editing_form())
                })
                .into_iter()
                .map(|t| t.id.clone())
                .collect()
        };
        // A sketch being edited brings its contextual tab forward once.
        let sketch_tab = self
            .sketch
            .as_ref()
            .map(|s| crate::shell::timeline_entity_id(s.sketch));
        if sketch_tab != self.sketch_tab_for {
            self.sketch_tab_for.clone_from(&sketch_tab);
            if sketch_tab.is_some() && tabs.iter().any(|t| t == "SketchTab") {
                self.tab.insert(active_ws.clone(), "SketchTab".to_owned());
            }
        }
        let selected = self
            .tab
            .get(&active_ws)
            .filter(|t| tabs.contains(t))
            .cloned()
            .or_else(|| tabs.first().cloned());
        if let Some(sel) = &selected
            && self.tab.get(&active_ws) != Some(sel)
        {
            self.tab.insert(active_ws.clone(), sel.clone());
        }
        let x0 = sw.right() + size::SWITCHER_GAP;
        let mut x = x0;
        for t in &tabs {
            let is_sel = selected.as_deref() == Some(t.as_str());
            let text = label(t).to_uppercase();
            let f = if is_sel {
                bold(font::TAB)
            } else {
                FontId::proportional(font::TAB)
            };
            let w = text_width(ui, &text, &bold(font::TAB)) + 28.0;
            let rect = Rect::from_min_size(pos2(x, bar.top()), vec2(w, size::TAB_TEXT_TOP + 16.0));
            let r = ui.interact(rect, ui.scope_id().with(("tab", t)), Sense::click());
            ui.painter().text(
                pos2(rect.center().x, bar.top() + size::TAB_TEXT_TOP),
                Align2::CENTER_TOP,
                &text,
                f,
                pal.text,
            );
            if is_sel {
                let y = bar.top() + size::TAB_TEXT_TOP + 12.0 + size::TAB_UNDERLINE_GAP;
                ui.painter().rect_filled(
                    Rect::from_min_size(pos2(rect.left(), y), vec2(w, size::TAB_UNDERLINE)),
                    0.0,
                    pal.text,
                );
            }
            if r.clicked() {
                acts.push(Act::Tab(active_ws.clone(), t.clone()));
            }
            x = rect.right();
        }
        // The panels of the selected tab.
        if let Some(tab) = selected.and_then(|t| {
            if in_flat {
                self.app
                    .layout
                    .all_tabs()
                    .iter()
                    .find(|v| v.asset == "FlatPatternAssetType" && v.id == t)
                    .cloned()
            } else {
                self.app.layout.tab(&active_ws, &t).cloned()
            }
        }) {
            let panels: Vec<crate::toolbars::ToolbarPanel> = tab
                .panels
                .iter()
                .filter_map(|p| self.app.layout.panel(&tab.asset, p).cloned())
                .filter(|p| p.is_shown(&|_| true))
                .collect();
            let caption_font = FontId::proportional(font::CAPTION);
            let captions: Vec<String> = panels
                .iter()
                .map(|p| format!("{} \u{25BE}", label(&p.id).to_uppercase()))
                .collect();
            let mut counts: Vec<usize> = panels.iter().map(|p| p.promoted.len()).collect();
            let widths = |counts: &[usize], ui: &Ui| -> Vec<f32> {
                counts
                    .iter()
                    .zip(&captions)
                    .map(|(n, c)| {
                        #[allow(clippy::cast_precision_loss)]
                        let row = *n as f32 * size::TOOL_PITCH + 8.0;
                        row.max(text_width(ui, c, &caption_font) + 16.0)
                            .max(size::PANEL_MIN_WIDTH)
                    })
                    .collect()
            };
            let room = bar.right() - x0 - size::QAT_LEFT;
            loop {
                let ws = widths(&counts, ui);
                if ws.iter().sum::<f32>() <= room {
                    break;
                }
                // Drop a button from the widest panel that still has more than one.
                let Some(widest) = (0..counts.len())
                    .filter(|&i| counts[i] > 1)
                    .max_by(|&a, &b| ws[a].total_cmp(&ws[b]))
                else {
                    break;
                };
                counts[widest] -= 1;
            }
            let ws = widths(&counts, ui);
            let mut px = x0;
            for (i, panel) in panels.iter().enumerate() {
                let w = ws[i];
                let prect = Rect::from_min_size(
                    pos2(px, bar.top() + size::PANEL_SEPARATOR_TOP),
                    vec2(w, size::PANEL_SEPARATOR_HEIGHT),
                );
                if i > 0 {
                    ui.painter().vline(
                        px,
                        prect.y_range(),
                        Stroke::new(1.0, pal.panel_separator()),
                    );
                }
                // The promoted buttons, centred.
                #[allow(clippy::cast_precision_loss)]
                let row_w = counts[i] as f32 * size::TOOL_PITCH;
                let mut bx = prect.center().x - row_w / 2.0;
                for id in panel.promoted.iter().take(counts[i]) {
                    let cell = Rect::from_min_size(
                        pos2(bx, prect.top() + 2.0),
                        vec2(size::TOOL_PITCH, size::TOOL_ICON + 4.0),
                    );
                    let text = label(id);
                    let r = ui
                        .interact(
                            cell,
                            ui.scope_id().with(("tool", &panel.id, id)),
                            Sense::click(),
                        )
                        .on_hover_text(&text);
                    if r.hovered() {
                        ui.painter().rect_filled(
                            icons::centred(cell, size::TOOL_ICON + 4.0),
                            2.0,
                            pal.hover,
                        );
                    }
                    icons::paint_command(
                        ui.painter(),
                        icons::centred(cell, size::TOOL_ICON),
                        &text,
                        pal.icon,
                    );
                    if r.clicked() {
                        acts.push(Act::Run(id.clone(), String::new()));
                    }
                    bx += size::TOOL_PITCH;
                }
                // The caption opens the panel's drop-down.
                let cap = Rect::from_center_size(
                    pos2(
                        prect.center().x,
                        bar.bottom() - size::PANEL_CAPTION_BOTTOM - 7.0,
                    ),
                    vec2(w - 4.0, 14.0),
                );
                let r = ui.interact(
                    cap,
                    ui.scope_id().with(("caption", &panel.id)),
                    Sense::click(),
                );
                if r.hovered() {
                    ui.painter().rect_filled(cap, 2.0, pal.hover);
                }
                ui.painter().text(
                    cap.center(),
                    Align2::CENTER_CENTER,
                    &captions[i],
                    caption_font.clone(),
                    pal.text,
                );
                let controls = panel.controls.clone();
                egui::Popup::menu(&r).show(|ui| self.controls_menu(ui, &controls, &mut acts));
                px += w;
            }
        }
        self.apply(acts);
    }

    // ------------------------------------------------------------------ timeline

    fn item_icon(kind: Option<&cw_design::EntryKind>) -> Option<Icon> {
        let name = format!("{kind:?}");
        if name.contains("Sketch") {
            Some(Icon::Sketch)
        } else if name.contains("Plane") {
            Some(Icon::Plane)
        } else if name.contains("Axis") {
            Some(Icon::Axis)
        } else if name.contains("Point") {
            Some(Icon::Point)
        } else {
            None
        }
    }

    /// The timeline at the bottom of the window.
    #[allow(clippy::too_many_lines)]
    pub(crate) fn timeline_bar(&mut self, ui: &mut Ui) {
        let pal = self.pal;
        let full = ui.max_rect();
        let bar = Rect::from_min_max(pos2(full.left(), full.top() + size::TIMELINE_GAP), full.max);
        ui.painter().rect_filled(full, 0.0, pal.surface_250);
        ui.painter().rect_filled(bar, 0.0, pal.surface_200);
        let mut acts = Vec::new();
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let tl = timeline::bar(doc.design());
        let selected: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let cy = bar.center().y;
        let count = tl.items.len();
        let mut x = bar.left() + size::TIMELINE_LEFT;
        for (icon, action, enabled, tip) in [
            (
                Icon::ToBeginning,
                Action::ToBeginning,
                tl.marker > 0,
                "Move to Beginning",
            ),
            (
                Icon::StepBack,
                Action::StepBack,
                tl.marker > 0,
                "Previous Step",
            ),
            (Icon::Play, Action::ToEnd, tl.marker < count, "Play"),
            (
                Icon::StepForward,
                Action::StepForward,
                tl.marker < count,
                "Next Step",
            ),
            (Icon::ToEnd, Action::ToEnd, tl.marker < count, "Move to End"),
        ] {
            let rect = Rect::from_center_size(pos2(x + 8.0, cy), vec2(16.0, 16.0));
            let r = ui
                .interact(
                    rect.expand(4.0),
                    ui.scope_id().with(("tlc", tip)),
                    Sense::click(),
                )
                .on_hover_text(tip);
            let c = if enabled { pal.icon } else { pal.disabled };
            icons::paint(ui.painter(), rect, icon, c);
            if enabled && r.clicked() {
                acts.push(Act::Timeline(action));
            }
            x += size::TIMELINE_PITCH;
        }
        x += size::TIMELINE_ITEMS_GAP - (size::TIMELINE_PITCH - 16.0);
        // The settings gear at the right.
        let gear = Rect::from_center_size(
            pos2(bar.right() - size::TIMELINE_GEAR_RIGHT - 8.0, cy),
            vec2(16.0, 16.0),
        );
        let gr = ui.interact(
            gear.expand(4.0),
            ui.scope_id().with("tlgear"),
            Sense::click(),
        );
        icons::paint(ui.painter(), gear, Icon::Gear, pal.icon);
        egui::Popup::menu(&gr).show(|ui| {
            if ui.button("Change to Direct Modeling").clicked() {
                acts.push(Act::Run(
                    "ChangeToDirectModelingCommand".to_owned(),
                    String::new(),
                ));
            }
            let mut hide = self.chrome.hide_inactive_features;
            if ui
                .checkbox(&mut hide, "Hide all inactive features")
                .clicked()
            {
                acts.push(Act::Flag(Flag::HideInactiveFeatures, hide));
            }
            let mut swatch = self.chrome.component_color_swatch;
            if ui.checkbox(&mut swatch, "Component Color Swatch").clicked() {
                acts.push(Act::Flag(Flag::ComponentColorSwatch, swatch));
            }
        });
        // The items with the history marker.
        let items_left = x;
        let mut marker_x = x;
        let mut item_rects = Vec::new();
        for (i, item) in tl.items.iter().enumerate() {
            if i == tl.marker {
                marker_x = x;
                x += 6.0;
            }
            let rect = Rect::from_center_size(
                pos2(x + size::TIMELINE_ITEM / 2.0, cy),
                vec2(size::TIMELINE_ITEM, size::TIMELINE_ITEM),
            );
            item_rects.push(rect);
            let id = timeline_entity_id(item.key);
            let r = ui
                .interact(rect, ui.scope_id().with(("item", &id)), Sense::click())
                .on_hover_text(if item.message.is_empty() {
                    item.name.clone()
                } else {
                    format!("{}\n{}", item.name, item.message)
                });
            let is_sel = selected.contains(&id);
            let error = format!("{:?}", item.health).contains("Error");
            let warning = format!("{:?}", item.health).contains("Warning");
            let (fill, border) = if error {
                (
                    theme::rgba(0xDD, 0x22, 0x22, if r.hovered() { 0.5 } else { 0.3 }),
                    Some(theme::hex(0xDD_2222)),
                )
            } else if warning {
                (
                    theme::rgba(0xFA, 0xA2, 0x1B, if r.hovered() { 0.5 } else { 0.3 }),
                    Some(theme::hex(0xFA_A21B)),
                )
            } else if is_sel {
                let [rr, g, b, _] = pal.accent.to_array();
                (
                    theme::rgba(rr, g, b, if r.hovered() { 0.5 } else { 0.3 }),
                    Some(pal.accent),
                )
            } else if r.hovered() {
                (pal.hover, None)
            } else {
                (Color32::TRANSPARENT, None)
            };
            ui.painter().rect_filled(rect, 2.0, fill);
            if let Some(b) = border {
                ui.painter()
                    .rect_stroke(rect, 2.0, Stroke::new(1.0, b), egui::StrokeKind::Inside);
            }
            let dim = item.is_rolled_back || item.is_suppressed;
            let c = if dim {
                pal.icon.gamma_multiply(theme::DISABLED_OPACITY)
            } else {
                pal.icon
            };
            let inner = icons::centred(rect, 16.0);
            match Self::item_icon(item.kind.as_ref()) {
                Some(icon) => icons::paint(ui.painter(), inner, icon, c),
                None => {
                    icons::paint_command(ui.painter(), icons::centred(rect, 20.0), &item.name, c)
                }
            }
            if item.is_suppressed {
                ui.painter()
                    .line_segment([rect.left_bottom(), rect.right_top()], Stroke::new(1.0, c));
            }
            if r.double_clicked() {
                acts.push(Act::Run("EditFeatureCommand".to_owned(), id.clone()));
            } else if r.clicked() {
                let m = ui.input(|i| i.modifiers);
                acts.push(Act::PickItem(
                    id.clone(),
                    Modifiers {
                        shift: m.shift,
                        ctrl: m.ctrl || m.command,
                    },
                ));
            }
            r.context_menu(|ui| {
                let mut ctx = crate::canvas::MenuContext::new(crate::canvas::MenuSource::Timeline);
                ctx.picks.push(vec!["Features".to_owned()]);
                ctx.suppressed = item.is_suppressed;
                ctx.group = item.is_group;
                ctx.timeline_item(item.key, item.kind.as_ref(), self.app.documents.active());
                let menu = crate::canvas::context_groups(&ctx);
                for (gi, group) in menu.into_iter().enumerate() {
                    if gi > 0 {
                        ui.separator();
                    }
                    for cmd in group {
                        if !ui.button(crate::labels::menu_label(cmd)).clicked() {
                            continue;
                        }
                        acts.push(match cmd {
                            "FusionEditFeatureCommand" => {
                                Act::Run("EditFeatureCommand".to_owned(), id.clone())
                            }
                            edit if crate::edit_feature::IDS.contains(&edit) => {
                                Act::Run(edit.to_owned(), id.clone())
                            }
                            "FusionRenameTimelineEntryCommand" => {
                                Act::StartRename(item.key, item.name.clone())
                            }
                            "FusionRollCommand" => Act::Timeline(Action::RollTo(item.key, false)),
                            "FusionSuppressCommand" | "FusionUnsuppressCommand" => {
                                Act::Timeline(Action::Suppress(item.key, !item.is_suppressed))
                            }
                            "FusionCreateGroupFeatureCommand" => Act::Timeline(Action::Group(i, i)),
                            "FusionExpandGroupFeatureCommand" => {
                                Act::Timeline(Action::Collapse(item.key, !item.is_collapsed))
                            }
                            "FusionDeleteCommand" => Act::Timeline(Action::Delete(item.key)),
                            other => Act::Run(other.to_owned(), item.name.clone()),
                        });
                    }
                }
            });
            x = rect.right() + 2.0;
        }
        if tl.marker >= count {
            marker_x = x + 2.0;
        }
        // The history marker: a bar with a handle; dragging it rolls the history.
        if count > 0 || tl.marker > 0 {
            let m = Rect::from_center_size(
                pos2(marker_x, cy),
                vec2(size::MARKER_WIDTH, size::MARKER_HEIGHT),
            );
            ui.painter().rect_filled(m, 0.0, pal.marker);
            let handle = Rect::from_center_size(pos2(marker_x, m.top()), vec2(8.0, 6.0));
            ui.painter().rect_filled(handle, 1.0, pal.marker);
            let grab = Rect::from_center_size(m.center(), vec2(10.0, size::MARKER_HEIGHT + 6.0));
            let r = ui.interact(grab, ui.scope_id().with("marker"), Sense::drag());
            if r.drag_stopped()
                && let Some(p) = r.interact_pointer_pos()
            {
                let pos = item_rects
                    .iter()
                    .position(|ir| p.x < ir.center().x)
                    .unwrap_or(count);
                acts.push(Act::Timeline(Action::SetMarker(pos)));
            }
            if r.dragged()
                && let Some(p) = r.interact_pointer_pos()
            {
                ui.painter().vline(
                    p.x.max(items_left),
                    m.y_range(),
                    Stroke::new(size::MARKER_WIDTH, pal.accent),
                );
            }
        }
        self.apply(acts);
    }
}

impl Shell {
    /// The name field of a timeline item being renamed.
    pub(crate) fn rename_dialog(&mut self, ctx: &egui::Context) {
        let Some((key, mut name)) = self.renaming.take() else {
            return;
        };
        let mut done = false;
        let mut keep = true;
        egui::Window::new("Rename")
            .collapsible(false)
            .resizable(false)
            .anchor(Align2::CENTER_BOTTOM, vec2(0.0, -(size::TIMELINE + 40.0)))
            .show(ctx, |ui| {
                let r = ui.text_edit_singleline(&mut name);
                r.request_focus();
                if ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                    done = true;
                }
                if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                    keep = false;
                }
            });
        if done {
            self.apply(vec![Act::Timeline(Action::Rename(key, name))]);
        } else if keep {
            self.renaming = Some((key, name));
        }
    }
}

fn label_or(id: &str, name: &str) -> String {
    if crate::labels::is_known(id) || name.is_empty() {
        label(id)
    } else {
        name.to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hide_and_show_pairs_follow_the_flags() {
        let mut c = Chrome::default();
        assert!(c.is_item_shown("HideViewCubeCommand"));
        assert!(!c.is_item_shown("ShowViewCubeCommand"));
        assert!(c.run("HideViewCubeCommand", None));
        assert!(!c.view_cube);
        assert!(c.is_item_shown("ShowViewCubeCommand"));
        assert!(c.is_item_shown("ShowTextCommandsCommand"));
        assert!(c.run("ResetToDefaultLayoutCommand", None));
        assert!(c.view_cube);
        assert!(!c.run("ExtrudeCommand", None));
        assert!(is_chrome_command("ShowBrowserCommand"));
        assert!(!is_chrome_command("UndoCommand"));
        assert!(c.is_item_shown("ShowWorkspaceFullScreenCommand"));
        assert!(!c.is_item_shown("ShowWorkspaceNormalCommand"));
        for id in NEVER_SHOWN {
            assert!(!c.is_item_shown(id), "{id}");
        }
        assert!(c.is_item_shown("PreferencesCommand"));
    }

    #[test]
    fn switcher_lists_workspaces_in_reference_order() {
        let e = Shell::workspace_entries();
        assert_eq!(e.first(), Some(&"FusionSolidEnvironment"));
        assert_eq!(e.last(), Some(&DRAWING_WORKSPACE));
        assert_eq!(label("Publisher3DEnvironment"), "Animation");
        assert_eq!(label(DRAWING_FROM[1]), "From Animation");
        let mut s = Shell::new(crate::app::Application::start(None));
        s.apply(vec![Act::Workspace("SimulationEnvironment".to_owned())]);
        assert_eq!(
            s.app.layout.active_workspace(),
            Some("SimulationEnvironment")
        );
    }

    #[test]
    fn fonts_have_a_bold_family() {
        let defs = font_definitions();
        assert!(defs.families.contains_key(&FontFamily::Name(BOLD.into())));
    }

    #[test]
    fn visuals_take_the_palette() {
        let pal = Palette::of(Theme::DarkBlue);
        let v = visuals(&pal, true);
        assert_eq!(v.panel_fill, pal.surface_200);
        assert_eq!(v.override_text_color, Some(pal.text));
    }
}
