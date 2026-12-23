//! Toolbars, tabs, panels, controls and workspaces (core-app-ui.md §6.3;
//! ui-commands-file-io.md §3, §4, §4.1).
//!
//! The model holds every toolbar (the quick-access and navigation bars), every asset-type
//! command toolbar with its tabs and panels, and every workspace. The defaults are built from
//! the bundled layout trees ([`crate::uitree`]); scripts and add-ins add their own tabs,
//! panels, controls and workspaces through the same collections.
//!
//! Control placement: an empty position id appends at the end; otherwise the control goes
//! before or after the control with that id, and an unknown position id appends at the end
//! without an error. A definition already present in the same container cannot be added
//! again (code 2); a separator id already used by a separator of the container is refused
//! (code 3); separators, drop-downs and split buttons created without an id get a generated
//! one.
//!
//! The visible toolbar follows the runtime rules of §4.1: a tab shows while the active
//! environment is one of its environments and, for a contextual tab, while its finish
//! command is visible; a panel shows while at least one promoted control is visible; a
//! panel's row displays the promoted controls whose position is below the row capacity and
//! whose command is visible, without back-filling hidden ones; demoting is allowed only while
//! more than one promoted control is visible.

use crate::error::{AppError, AppResult, api};
use crate::ids::{generate_id, is_valid_id};
use crate::uitree::{LayoutFile, Node};

/// One control of a toolbar, panel or drop-down.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ToolbarControl {
    /// A button for a command definition; the control id is the definition id.
    Command {
        /// The definition id.
        id: String,
        /// Shown in the panel row.
        is_promoted: bool,
        /// Shown in the row after a customization reset.
        is_promoted_by_default: bool,
        /// Visible.
        is_visible: bool,
    },
    /// A drop-down holding further controls.
    DropDown {
        /// The id.
        id: String,
        /// The text shown in menus.
        name: String,
        /// The icon folder.
        resource_folder: String,
        /// The nested controls.
        controls: ToolbarControls,
        /// Visible.
        is_visible: bool,
    },
    /// A split button.
    SplitButton {
        /// The id.
        id: String,
        /// The default definition.
        default_definition: String,
        /// The other definitions in the drop-down.
        additional_definitions: Vec<String>,
        /// Whether the last used definition replaces the default on the button.
        is_last_used_shown: bool,
        /// Visible.
        is_visible: bool,
    },
    /// A separator.
    Separator {
        /// The id.
        id: String,
        /// Visible.
        is_visible: bool,
    },
}

impl ToolbarControl {
    /// The control id.
    #[must_use]
    pub fn id(&self) -> &str {
        match self {
            Self::Command { id, .. }
            | Self::DropDown { id, .. }
            | Self::SplitButton { id, .. }
            | Self::Separator { id, .. } => id,
        }
    }

    /// Whether it is visible.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        match self {
            Self::Command { is_visible, .. }
            | Self::DropDown { is_visible, .. }
            | Self::SplitButton { is_visible, .. }
            | Self::Separator { is_visible, .. } => *is_visible,
        }
    }

    /// Shows or hides the control.
    pub fn set_visible(&mut self, visible: bool) {
        match self {
            Self::Command { is_visible, .. }
            | Self::DropDown { is_visible, .. }
            | Self::SplitButton { is_visible, .. }
            | Self::Separator { is_visible, .. } => *is_visible = visible,
        }
    }
}

/// An ordered list of controls.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ToolbarControls {
    items: Vec<ToolbarControl>,
}

impl ToolbarControls {
    /// The number of controls.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// The control at `index` (user-interface order).
    ///
    /// # Errors
    /// Code 3 for an index at or beyond the count.
    pub fn item(&self, index: usize) -> AppResult<&ToolbarControl> {
        api(|| {
            self.items
                .get(index)
                .ok_or_else(|| AppError::bad_call("the index is out of range"))
        })
    }

    /// The control with `id` in this list; `None` when absent.
    #[must_use]
    pub fn item_by_id(&self, id: &str) -> Option<&ToolbarControl> {
        self.items.iter().find(|c| c.id() == id)
    }

    /// The control with `id` in this list, for editing.
    pub fn item_by_id_mut(&mut self, id: &str) -> Option<&mut ToolbarControl> {
        self.items.iter_mut().find(|c| c.id() == id)
    }

    /// The controls in order.
    pub fn iter(&self) -> impl Iterator<Item = &ToolbarControl> {
        self.items.iter()
    }

    /// The index of a control.
    #[must_use]
    pub fn index_of(&self, id: &str) -> Option<usize> {
        self.items.iter().position(|c| c.id() == id)
    }

    /// The command ids of this list and every nested drop-down, in order.
    #[must_use]
    pub fn command_ids(&self) -> Vec<String> {
        let mut out = Vec::new();
        for c in &self.items {
            match c {
                ToolbarControl::Command { id, .. } => out.push(id.clone()),
                ToolbarControl::DropDown { controls, .. } => out.extend(controls.command_ids()),
                ToolbarControl::SplitButton {
                    default_definition,
                    additional_definitions,
                    ..
                } => {
                    out.push(default_definition.clone());
                    out.extend(additional_definitions.iter().cloned());
                }
                ToolbarControl::Separator { .. } => {}
            }
        }
        out
    }

    fn position(&self, position_id: &str, is_before: bool) -> usize {
        if position_id.is_empty() {
            return self.items.len();
        }
        match self.index_of(position_id) {
            Some(i) if is_before => i,
            Some(i) => i + 1,
            None => self.items.len(),
        }
    }

    fn insert(&mut self, control: ToolbarControl, position_id: &str, is_before: bool) -> usize {
        let at = self.position(position_id, is_before);
        self.items.insert(at, control);
        at
    }

    /// `addCommand`: a button for a definition, placed by the position rule.
    ///
    /// # Errors
    /// Code 3 for an empty definition id; code 2 when the definition is already in this
    /// list.
    pub fn add_command(
        &mut self,
        definition_id: &str,
        position_id: &str,
        is_before: bool,
    ) -> AppResult<usize> {
        api(|| {
            if definition_id.is_empty() {
                return Err(AppError::bad_call("a command definition is required"));
            }
            if self
                .items
                .iter()
                .any(|c| matches!(c, ToolbarControl::Command { id, .. } if id == definition_id))
            {
                return Err(AppError::internal(
                    "the command is already in this container",
                ));
            }
            Ok(self.insert(
                ToolbarControl::Command {
                    id: definition_id.to_owned(),
                    is_promoted: false,
                    is_promoted_by_default: false,
                    is_visible: true,
                },
                position_id,
                is_before,
            ))
        })
    }

    /// `addSeparator`.
    ///
    /// # Errors
    /// Code 3 for an id already used by a separator of this list or one that breaks the id
    /// rule.
    pub fn add_separator(
        &mut self,
        id: &str,
        position_id: &str,
        is_before: bool,
    ) -> AppResult<usize> {
        api(|| {
            if !is_valid_id(id) {
                return Err(AppError::bad_call(
                    "the id has characters that are not allowed",
                ));
            }
            let id = if id.is_empty() {
                generate_id()
            } else {
                if self
                    .items
                    .iter()
                    .any(|c| matches!(c, ToolbarControl::Separator { id: s, .. } if s == id))
                {
                    return Err(AppError::bad_call("a separator with this id exists"));
                }
                id.to_owned()
            };
            Ok(self.insert(
                ToolbarControl::Separator {
                    id,
                    is_visible: true,
                },
                position_id,
                is_before,
            ))
        })
    }

    /// `addDropDown`: `id_taken` tells whether an id is used by a command definition (a
    /// drop-down shares the definition id space).
    ///
    /// # Errors
    /// Code 3 for an id that breaks the id rule or is used by a definition.
    pub fn add_drop_down(
        &mut self,
        text: &str,
        resource_folder: &str,
        id: &str,
        position_id: &str,
        is_before: bool,
        id_taken: &dyn Fn(&str) -> bool,
    ) -> AppResult<usize> {
        api(|| {
            if !is_valid_id(id) {
                return Err(AppError::bad_call(
                    "the id has characters that are not allowed",
                ));
            }
            if !id.is_empty() && id_taken(id) {
                return Err(AppError::bad_call("the id is used by a command definition"));
            }
            let id = if id.is_empty() {
                generate_id()
            } else {
                id.to_owned()
            };
            Ok(self.insert(
                ToolbarControl::DropDown {
                    id,
                    name: text.to_owned(),
                    resource_folder: resource_folder.to_owned(),
                    controls: Self::default(),
                    is_visible: true,
                },
                position_id,
                is_before,
            ))
        })
    }

    /// `addSplitButton`: the default definition also shows in the drop-down.
    ///
    /// # Errors
    /// Code 3 for an empty default definition or an id that breaks the id rule; code 2 for
    /// an id used by a definition.
    #[allow(clippy::too_many_arguments)]
    pub fn add_split_button(
        &mut self,
        default_definition: &str,
        additional_definitions: &[String],
        show_last_used: bool,
        id: &str,
        position_id: &str,
        is_before: bool,
        id_taken: &dyn Fn(&str) -> bool,
    ) -> AppResult<usize> {
        api(|| {
            if default_definition.is_empty() {
                return Err(AppError::bad_call("a default definition is required"));
            }
            if !is_valid_id(id) {
                return Err(AppError::bad_call(
                    "the id has characters that are not allowed",
                ));
            }
            if !id.is_empty() && id_taken(id) {
                return Err(AppError::internal("the split button could not be created"));
            }
            let id = if id.is_empty() {
                generate_id()
            } else {
                id.to_owned()
            };
            Ok(self.insert(
                ToolbarControl::SplitButton {
                    id,
                    default_definition: default_definition.to_owned(),
                    additional_definitions: additional_definitions.to_vec(),
                    is_last_used_shown: show_last_used,
                    is_visible: true,
                },
                position_id,
                is_before,
            ))
        })
    }

    /// `deleteMe` of a control.
    ///
    /// # Errors
    /// Code 4 when no control has the id.
    pub fn delete(&mut self, id: &str) -> AppResult<bool> {
        api(|| {
            let at = self
                .index_of(id)
                .ok_or_else(|| AppError::deleted("the control no longer exists"))?;
            self.items.remove(at);
            Ok(true)
        })
    }

    /// The drop-down with `id` (searched in nested drop-downs too), for editing.
    pub fn drop_down_mut(&mut self, id: &str) -> Option<&mut Self> {
        for c in &mut self.items {
            if let ToolbarControl::DropDown {
                id: d, controls, ..
            } = c
            {
                if d == id {
                    return Some(controls);
                }
                if let Some(found) = controls.drop_down_mut(id) {
                    return Some(found);
                }
            }
        }
        None
    }

    /// Builds the controls of a layout element's children.
    fn from_layout(nodes: &[Node]) -> Self {
        let mut items = Vec::new();
        for n in nodes {
            let control = match n.element.as_str() {
                "Button" | "DropDownItem" | "DropdownItem" | "RadioButton" | "MenuItem"
                | "Label" | "Widget" => ToolbarControl::Command {
                    id: n.id().to_owned(),
                    is_promoted: false,
                    is_promoted_by_default: false,
                    is_visible: true,
                },
                "DropDownButton" | "Menu" => ToolbarControl::DropDown {
                    id: if n.id().is_empty() {
                        generate_id()
                    } else {
                        n.id().to_owned()
                    },
                    name: String::new(),
                    resource_folder: String::new(),
                    controls: Self::from_layout(&n.children),
                    is_visible: true,
                },
                "Separator" | "WeaveSeparator" => ToolbarControl::Separator {
                    id: if n.id().is_empty() {
                        generate_id()
                    } else {
                        n.id().to_owned()
                    },
                    is_visible: true,
                },
                _ => continue,
            };
            items.push(control);
        }
        Self { items }
    }
}

/// A free-standing toolbar (`QAT`, `NavToolbar`, ...).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Toolbar {
    /// The id.
    pub id: String,
    /// The controls.
    pub controls: ToolbarControls,
}

/// One panel.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ToolbarPanel {
    /// The id (unique across all panels of one asset toolbar).
    pub id: String,
    /// The visible name.
    pub name: String,
    /// The asset toolbar it belongs to.
    pub asset: String,
    /// Everything in the panel drop-down.
    pub controls: ToolbarControls,
    /// The promoted controls in row order.
    pub promoted: Vec<String>,
    /// The promoted controls of the default layout, in row order.
    pub promoted_by_default: Vec<String>,
    /// A visibility override (`None`: follows the workspace).
    pub is_visible: Option<bool>,
    /// The workspaces it shows in (empty: every workspace of its tabs).
    pub related_workspaces: Vec<String>,
    /// The product type.
    pub product_type: String,
    /// The application's own.
    pub is_native: bool,
    /// Whether the user changed the promotion.
    pub is_customized: bool,
}

impl ToolbarPanel {
    /// `promote(byDefault, positionID, isBefore)` of a command control: true when it is
    /// promoted or already was; false when the control is not in the panel.
    pub fn promote(
        &mut self,
        id: &str,
        by_default: bool,
        position_id: &str,
        is_before: bool,
    ) -> bool {
        let Some(ToolbarControl::Command {
            is_promoted,
            is_promoted_by_default,
            ..
        }) = self.controls.item_by_id_mut(id)
        else {
            return false;
        };
        *is_promoted = true;
        if by_default {
            *is_promoted_by_default = true;
        }
        if !self.promoted.iter().any(|p| p == id) {
            let at = if position_id.is_empty() {
                self.promoted.len()
            } else {
                match self.promoted.iter().position(|p| p == position_id) {
                    Some(i) if is_before => i,
                    Some(i) => i + 1,
                    None => self.promoted.len(),
                }
            };
            self.promoted.insert(at, id.to_owned());
        }
        if by_default && !self.promoted_by_default.iter().any(|p| p == id) {
            self.promoted_by_default.push(id.to_owned());
        }
        true
    }

    /// The number of promoted controls whose command is visible.
    #[must_use]
    pub fn visible_promoted_count(&self, visible: &dyn Fn(&str) -> bool) -> usize {
        self.promoted.iter().filter(|p| visible(p)).count()
    }

    /// Whether the panel shows: an override wins, otherwise at least one promoted control
    /// must be visible.
    #[must_use]
    pub fn is_shown(&self, visible: &dyn Fn(&str) -> bool) -> bool {
        self.is_visible
            .unwrap_or_else(|| self.visible_promoted_count(visible) > 0)
    }

    /// The row as displayed: one entry per row position below `row_count`, holding the
    /// promoted id when its command is visible (hidden ones leave a gap).
    #[must_use]
    pub fn row(&self, row_count: usize, visible: &dyn Fn(&str) -> bool) -> Vec<Option<String>> {
        self.promoted
            .iter()
            .take(row_count)
            .map(|p| visible(p).then(|| p.clone()))
            .collect()
    }

    /// Demotes a promoted control (the user un-checks it): allowed only while more than one
    /// promoted control is visible. Returns whether it was demoted.
    pub fn demote(&mut self, id: &str, visible: &dyn Fn(&str) -> bool) -> bool {
        if self.visible_promoted_count(visible) <= 1 {
            return false;
        }
        let Some(at) = self.promoted.iter().position(|p| p == id) else {
            return false;
        };
        self.promoted.remove(at);
        if let Some(ToolbarControl::Command { is_promoted, .. }) = self.controls.item_by_id_mut(id)
        {
            *is_promoted = false;
        }
        self.is_customized = true;
        true
    }

    /// Resets the panel's customization to the default promotion.
    pub fn reset_customization(&mut self) {
        self.promoted.clone_from(&self.promoted_by_default);
        let promoted = self.promoted.clone();
        for c in &mut self.controls.items {
            if let ToolbarControl::Command {
                id, is_promoted, ..
            } = c
            {
                *is_promoted = promoted.contains(id);
            }
        }
        self.is_customized = false;
    }
}

/// One tab.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ToolbarTab {
    /// The id.
    pub id: String,
    /// The visible name.
    pub name: String,
    /// The asset toolbar it belongs to.
    pub asset: String,
    /// The environments it shows in.
    pub environments: Vec<String>,
    /// The environment it switches to (`TabEnvironment`), or "".
    pub tab_environment: String,
    /// The finish command of a contextual tab, or "".
    pub contextual_finish_id: String,
    /// The design modes it applies to (empty: all).
    pub applicable_modes: Vec<String>,
    /// The panel ids in left-to-right order.
    pub panels: Vec<String>,
    /// The application's own.
    pub is_native: bool,
    /// Visible.
    pub is_visible: bool,
    /// The product type.
    pub product_type: String,
}

impl ToolbarTab {
    /// Whether the tab is contextual (it has a finish command).
    #[must_use]
    pub fn is_contextual(&self) -> bool {
        !self.contextual_finish_id.is_empty()
    }

    /// Whether the tab shows: the active environment is one of its environments, the design
    /// mode is one of its modes, and a contextual tab's finish command is visible.
    #[must_use]
    pub fn is_shown(
        &self,
        active_environment: Option<&str>,
        mode: &str,
        visible: &dyn Fn(&str) -> bool,
    ) -> bool {
        let Some(env) = active_environment else {
            return false;
        };
        self.is_visible
            && self.environments.iter().any(|e| e == env)
            && (self.applicable_modes.is_empty() || self.applicable_modes.iter().any(|m| m == mode))
            && (!self.is_contextual() || visible(&self.contextual_finish_id))
    }
}

/// One workspace.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Workspace {
    /// The environment id.
    pub id: String,
    /// The visible name.
    pub name: String,
    /// The product type.
    pub product_type: String,
    /// The asset toolbar its tabs come from.
    pub asset: String,
    /// The application's own.
    pub is_native: bool,
    /// The icon folder.
    pub resource_folder: String,
    /// The tool clip image.
    pub tool_clip_filename: String,
    /// The tooltip.
    pub tooltip: String,
    /// The extended tooltip.
    pub tooltip_description: String,
}

/// A workspace transition notice, in firing order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum WorkspaceNotice {
    /// `workspacePreDeactivate`.
    PreDeactivate(String),
    /// `workspaceDeactivated`.
    Deactivated(String),
    /// `workspacePreActivate`.
    PreActivate(String),
    /// `workspaceActivated`.
    Activated(String),
}

/// The tab bar's selection state (§4.1 rule 2).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TabBar {
    /// The shown tabs: (id, contextual).
    pub tabs: Vec<(String, bool)>,
    /// The current tab index.
    pub current: Option<usize>,
    /// The remembered index (−1: none).
    pub last_active: i64,
}

impl TabBar {
    /// An empty bar.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            tabs: Vec::new(),
            current: None,
            last_active: -1,
        }
    }

    /// The current tab id.
    #[must_use]
    pub fn current_id(&self) -> Option<&str> {
        self.current
            .and_then(|i| self.tabs.get(i))
            .map(|(id, _)| id.as_str())
    }

    fn restorable(&self) -> bool {
        let count = i64::try_from(self.tabs.len()).unwrap_or(i64::MAX);
        self.last_active > -1 && self.last_active < count - 1
    }

    /// The user selects a tab.
    pub fn select(&mut self, index: usize) {
        if index < self.tabs.len() {
            self.current = Some(index);
        }
    }

    /// A tab button is created at `index`.
    pub fn created(&mut self, index: usize, id: &str, contextual: bool) {
        let index = index.min(self.tabs.len());
        self.tabs.insert(index, (id.to_owned(), contextual));
        if let Some(c) = self.current.as_mut()
            && *c >= index
        {
            *c += 1;
        }
        if contextual {
            self.last_active = self.current.map_or(-1, |c| i64::try_from(c).unwrap_or(-1));
            self.current = Some(index);
        } else if self.current.is_none() {
            self.current = Some(index);
        } else if self.restorable() {
            self.current = usize::try_from(self.last_active).ok();
            self.last_active = -1;
        }
    }

    /// The tab button at `index` is destroyed.
    pub fn destroyed(&mut self, index: usize) {
        if index >= self.tabs.len() {
            return;
        }
        let (_, contextual) = self.tabs.remove(index);
        let was_current = self.current == Some(index);
        if let Some(c) = self.current.as_mut()
            && *c > index
        {
            *c -= 1;
        }
        if was_current {
            self.current = if self.tabs.is_empty() {
                None
            } else {
                Some(index.min(self.tabs.len() - 1))
            };
            if contextual && self.restorable() {
                self.current = usize::try_from(self.last_active).ok();
                self.last_active = -1;
            }
        }
    }

    /// Brings the bar to `shown` (in order): tabs no longer shown are destroyed, then new
    /// ones created at their positions.
    pub fn sync(&mut self, shown: &[(String, bool)]) {
        let mut i = 0;
        while i < self.tabs.len() {
            if shown.iter().any(|(id, _)| *id == self.tabs[i].0) {
                i += 1;
            } else {
                self.destroyed(i);
            }
        }
        for (k, (id, contextual)) in shown.iter().enumerate() {
            if !self.tabs.iter().any(|(t, _)| t == id) {
                self.created(k, id, *contextual);
            }
        }
    }
}

/// Every workspace, tab, panel and toolbar.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Layout {
    workspaces: Vec<Workspace>,
    tabs: Vec<ToolbarTab>,
    panels: Vec<ToolbarPanel>,
    toolbars: Vec<Toolbar>,
    menus: ToolbarControls,
    active_workspace: Option<String>,
    notices: Vec<WorkspaceNotice>,
}

/// The product types workspaces may belong to.
pub const PRODUCT_TYPES: [&str; 6] = [
    "DesignProductType",
    "CAMProductType",
    "FusionDrawingProductType",
    "SimStudiesProductType",
    "AnimationProductType",
    "FlatPatternProductType",
];

/// The product type of the tabs and panels of an asset toolbar.
#[must_use]
pub fn asset_product_type(asset: &str) -> &'static str {
    match asset {
        "CAMAssetType" | "MachineBuilderToolbar" => "CAMProductType",
        "FusionDrawingAssetType" => "FusionDrawingProductType",
        "FlatPatternAssetType" => "FlatPatternProductType",
        "AnimationAssetType" => "AnimationProductType",
        "SimulationToolbar" => "SimStudiesProductType",
        _ => "DesignProductType",
    }
}

fn split_list(text: Option<&str>) -> Vec<String> {
    text.unwrap_or("")
        .split(';')
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
        .collect()
}

impl Layout {
    /// An empty layout.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Builds the default layout from layout files. Files are read in order; a toolbar id
    /// already built is kept (the first file wins). `skip` lists file keys to ignore.
    #[must_use]
    pub fn from_layout(files: &[LayoutFile], skip: &[&str]) -> Self {
        let mut layout = Self::new();
        // The base toolbars (`Commands/...`) come first; a module's toolbar with the same id
        // adds its controls after the base ones.
        let mut ordered: Vec<&LayoutFile> = files
            .iter()
            .filter(|f| !skip.contains(&f.key.as_str()))
            .collect();
        ordered.sort_by_key(|f| !f.key.starts_with("Commands/"));
        for f in ordered {
            for n in f.walk() {
                match n.element.as_str() {
                    "CommandToolbar" => layout.add_asset_toolbar(n),
                    "Toolbar" => {
                        let added = ToolbarControls::from_layout(&n.children);
                        if let Some(t) = layout.toolbars.iter_mut().find(|t| t.id == n.id()) {
                            for c in added.items {
                                if t.controls.item_by_id(c.id()).is_none() {
                                    t.controls.items.push(c);
                                }
                            }
                        } else {
                            layout.toolbars.push(Toolbar {
                                id: n.id().to_owned(),
                                controls: added,
                            });
                        }
                    }
                    "MenuBar" => {
                        layout.menus = ToolbarControls::from_layout(&n.children);
                    }
                    _ => {}
                }
            }
        }
        layout
    }

    fn add_asset_toolbar(&mut self, node: &Node) {
        let asset = node.id().to_owned();
        let product = asset_product_type(&asset).to_owned();
        for n in &node.children {
            match n.element.as_str() {
                "Tab" => {
                    if self.tabs.iter().any(|t| t.asset == asset && t.id == n.id()) {
                        continue;
                    }
                    self.tabs.push(ToolbarTab {
                        id: n.id().to_owned(),
                        name: n.id().trim_end_matches("Tab").to_owned(),
                        asset: asset.clone(),
                        environments: split_list(n.attr("Environment")),
                        tab_environment: n.attr("TabEnvironment").unwrap_or("").to_owned(),
                        contextual_finish_id: n.attr("ContextualFinishId").unwrap_or("").to_owned(),
                        applicable_modes: split_list(n.attr("ApplicableModes")),
                        panels: split_list(n.attr("Panels")),
                        is_native: true,
                        is_visible: true,
                        product_type: product.clone(),
                    });
                }
                "Panel" => {
                    if self
                        .panels
                        .iter()
                        .any(|p| p.asset == asset && p.id == n.id())
                    {
                        continue;
                    }
                    let promoted: Vec<String> = n
                        .child("Controls")
                        .map(|c| {
                            c.children
                                .iter()
                                .filter(|x| !x.id().is_empty())
                                .map(|x| x.id().to_owned())
                                .collect()
                        })
                        .unwrap_or_default();
                    let mut controls = n
                        .child("PanelDropdown")
                        .map(|d| ToolbarControls::from_layout(&d.children))
                        .unwrap_or_default();
                    // A promoted command missing from the drop-down still belongs to the
                    // panel.
                    for p in &promoted {
                        if !controls.command_ids().contains(p) {
                            controls.items.push(ToolbarControl::Command {
                                id: p.clone(),
                                is_promoted: false,
                                is_promoted_by_default: false,
                                is_visible: true,
                            });
                        }
                    }
                    for c in &mut controls.items {
                        if let ToolbarControl::Command {
                            id,
                            is_promoted,
                            is_promoted_by_default,
                            ..
                        } = c
                            && promoted.contains(id)
                        {
                            *is_promoted = true;
                            *is_promoted_by_default = true;
                        }
                    }
                    self.panels.push(ToolbarPanel {
                        id: n.id().to_owned(),
                        name: n.id().trim_end_matches("Panel").to_owned(),
                        asset: asset.clone(),
                        controls,
                        promoted: promoted.clone(),
                        promoted_by_default: promoted,
                        is_visible: None,
                        related_workspaces: Vec::new(),
                        product_type: product.clone(),
                        is_native: true,
                        is_customized: false,
                    });
                }
                _ => {}
            }
        }
    }

    // ------------------------------------------------------------------ workspaces

    /// Registers one of the application's own workspaces.
    pub fn add_native_workspace(&mut self, id: &str, name: &str, product_type: &str, asset: &str) {
        self.workspaces.push(Workspace {
            id: id.to_owned(),
            name: name.to_owned(),
            product_type: product_type.to_owned(),
            asset: asset.to_owned(),
            is_native: true,
            resource_folder: String::new(),
            tool_clip_filename: String::new(),
            tooltip: String::new(),
            tooltip_description: String::new(),
        });
    }

    /// `Workspaces.add`: the resource folder must hold the two workspace icons.
    ///
    /// # Errors
    /// Code 3 for an unknown product type, an id that breaks the id rule or is in use, or a
    /// folder without `49X31.png` and `98x62.png`.
    pub fn add_workspace(
        &mut self,
        product_type: &str,
        id: &str,
        name: &str,
        resource_folder: &str,
    ) -> AppResult<usize> {
        api(|| {
            if !PRODUCT_TYPES.contains(&product_type) {
                return Err(AppError::bad_call("unknown product type"));
            }
            if !is_valid_id(id) {
                return Err(AppError::bad_call(
                    "the id has characters that are not allowed",
                ));
            }
            let dir = std::path::Path::new(resource_folder);
            if !dir.join("49X31.png").is_file() || !dir.join("98x62.png").is_file() {
                return Err(AppError::bad_call(
                    "the resource folder lacks the workspace icons",
                ));
            }
            if self.workspaces.iter().any(|w| w.id == id) {
                return Err(AppError::bad_call("a workspace with this id exists"));
            }
            let asset = self
                .workspaces
                .iter()
                .find(|w| w.product_type == product_type)
                .map(|w| w.asset.clone())
                .unwrap_or_default();
            self.workspaces.push(Workspace {
                id: id.to_owned(),
                name: name.to_owned(),
                product_type: product_type.to_owned(),
                asset,
                is_native: false,
                resource_folder: resource_folder.to_owned(),
                tool_clip_filename: String::new(),
                tooltip: String::new(),
                tooltip_description: String::new(),
            });
            Ok(self.workspaces.len() - 1)
        })
    }

    /// The workspaces in registration order.
    #[must_use]
    pub fn workspaces(&self) -> &[Workspace] {
        &self.workspaces
    }

    /// The workspace with `id`.
    #[must_use]
    pub fn workspace(&self, id: &str) -> Option<&Workspace> {
        self.workspaces.iter().find(|w| w.id == id)
    }

    /// The workspace with `id`, for editing.
    pub fn workspace_mut(&mut self, id: &str) -> Option<&mut Workspace> {
        self.workspaces.iter_mut().find(|w| w.id == id)
    }

    /// `workspacesByProductType`.
    ///
    /// # Errors
    /// Code 3 for an unknown product type.
    pub fn workspaces_by_product_type(&self, product_type: &str) -> AppResult<Vec<&Workspace>> {
        api(|| {
            if !PRODUCT_TYPES.contains(&product_type) {
                return Err(AppError::bad_call("unknown product type"));
            }
            Ok(self
                .workspaces
                .iter()
                .filter(|w| w.product_type == product_type)
                .collect())
        })
    }

    /// The active workspace id.
    #[must_use]
    pub fn active_workspace(&self) -> Option<&str> {
        self.active_workspace.as_deref()
    }

    /// `Workspace.activate`: `available` tells whether the workspace's product can be
    /// active. Fires the four transition notices; activating the active workspace does
    /// nothing.
    ///
    /// # Errors
    /// Code 4 for an unknown workspace; code 3 when its product cannot be active.
    pub fn activate_workspace(
        &mut self,
        id: &str,
        available: &dyn Fn(&Workspace) -> bool,
    ) -> AppResult<bool> {
        api(|| {
            let ws = self
                .workspace(id)
                .ok_or_else(|| AppError::deleted("the workspace no longer exists"))?;
            if !available(ws) {
                return Err(AppError::bad_call("the workspace cannot be activated here"));
            }
            if self.active_workspace.as_deref() == Some(id) {
                return Ok(true);
            }
            if let Some(old) = self.active_workspace.take() {
                self.notices
                    .push(WorkspaceNotice::PreDeactivate(old.clone()));
                self.notices.push(WorkspaceNotice::Deactivated(old));
            }
            self.notices
                .push(WorkspaceNotice::PreActivate(id.to_owned()));
            self.active_workspace = Some(id.to_owned());
            self.notices.push(WorkspaceNotice::Activated(id.to_owned()));
            Ok(true)
        })
    }

    /// Leaves the active workspace (no product active).
    pub fn deactivate_workspace(&mut self) {
        if let Some(old) = self.active_workspace.take() {
            self.notices
                .push(WorkspaceNotice::PreDeactivate(old.clone()));
            self.notices.push(WorkspaceNotice::Deactivated(old));
        }
    }

    /// Takes the workspace notices recorded since the last call.
    pub fn take_notices(&mut self) -> Vec<WorkspaceNotice> {
        std::mem::take(&mut self.notices)
    }

    /// `Workspace.deleteMe`.
    ///
    /// # Errors
    /// Code 4 for an unknown workspace; code 3 for a native or the active workspace.
    pub fn delete_workspace(&mut self, id: &str) -> AppResult<bool> {
        api(|| {
            let at = self
                .workspaces
                .iter()
                .position(|w| w.id == id)
                .ok_or_else(|| AppError::deleted("the workspace no longer exists"))?;
            if self.workspaces[at].is_native {
                return Err(AppError::bad_call("native workspaces cannot be deleted"));
            }
            if self.active_workspace.as_deref() == Some(id) {
                return Err(AppError::bad_call("the active workspace cannot be deleted"));
            }
            self.workspaces.remove(at);
            Ok(true)
        })
    }

    // ------------------------------------------------------------------ tabs

    /// Every tab.
    #[must_use]
    pub fn all_tabs(&self) -> &[ToolbarTab] {
        &self.tabs
    }

    /// The tabs of a workspace in order: the tabs of its asset toolbar that list it.
    #[must_use]
    pub fn workspace_tabs(&self, workspace: &str) -> Vec<&ToolbarTab> {
        let Some(ws) = self.workspace(workspace) else {
            return Vec::new();
        };
        self.tabs
            .iter()
            .filter(|t| t.asset == ws.asset && t.environments.iter().any(|e| e == workspace))
            .collect()
    }

    /// The tab with `id` in a workspace.
    #[must_use]
    pub fn tab(&self, workspace: &str, id: &str) -> Option<&ToolbarTab> {
        self.workspace_tabs(workspace)
            .into_iter()
            .find(|t| t.id == id)
    }

    fn tab_index(&self, workspace: &str, id: &str) -> Option<usize> {
        let asset = self.workspace(workspace)?.asset.clone();
        self.tabs.iter().position(|t| {
            t.asset == asset && t.id == id && t.environments.iter().any(|e| e == workspace)
        })
    }

    /// The tab with `id` in a workspace, for editing.
    pub fn tab_mut(&mut self, workspace: &str, id: &str) -> Option<&mut ToolbarTab> {
        let at = self.tab_index(workspace, id)?;
        self.tabs.get_mut(at)
    }

    /// `ToolbarTabs.add` on a workspace: appended to the workspace's tabs.
    ///
    /// # Errors
    /// Code 4 for an unknown workspace; code 3 for an empty or invalid id or an id used by a
    /// tab.
    pub fn add_tab(&mut self, workspace: &str, id: &str, name: &str) -> AppResult<usize> {
        api(|| {
            let ws = self
                .workspace(workspace)
                .ok_or_else(|| AppError::deleted("the workspace no longer exists"))?
                .clone();
            if id.is_empty() || !is_valid_id(id) {
                return Err(AppError::bad_call("the tab id is not valid"));
            }
            if self.tabs.iter().any(|t| t.id == id) {
                return Err(AppError::bad_call("a tab with this id exists"));
            }
            Ok(self.push_tab(&ws, id, name))
        })
    }

    /// Appends a tab to a workspace without the uniqueness check (the utilities tab a
    /// workspace gets for loose panels shares its id with the other workspaces' ones).
    fn push_tab(&mut self, ws: &Workspace, id: &str, name: &str) -> usize {
        self.tabs.push(ToolbarTab {
            id: id.to_owned(),
            name: name.to_owned(),
            asset: ws.asset.clone(),
            environments: vec![ws.id.clone()],
            tab_environment: String::new(),
            contextual_finish_id: String::new(),
            applicable_modes: Vec::new(),
            panels: Vec::new(),
            is_native: false,
            is_visible: true,
            product_type: ws.product_type.clone(),
        });
        self.tabs.len() - 1
    }

    /// `ToolbarTab.move`: places the tab before or after a sibling tab of the workspace.
    ///
    /// # Errors
    /// Code 3 when the position tab is not a sibling; code 4 for an unknown tab.
    pub fn move_tab(
        &mut self,
        workspace: &str,
        id: &str,
        position_id: &str,
        is_before: bool,
    ) -> AppResult<bool> {
        api(|| {
            let from = self
                .tab_index(workspace, id)
                .ok_or_else(|| AppError::deleted("the tab no longer exists"))?;
            if self.tab_index(workspace, position_id).is_none() || position_id == id {
                return Err(AppError::bad_call("the position tab is not a sibling"));
            }
            let tab = self.tabs.remove(from);
            let to = self
                .tab_index(workspace, position_id)
                .ok_or_else(|| AppError::internal("the position tab vanished"))?;
            self.tabs.insert(if is_before { to } else { to + 1 }, tab);
            Ok(true)
        })
    }

    /// `ToolbarTab.deleteMe`.
    ///
    /// # Errors
    /// Code 4 for an unknown tab; code 3 for a native tab.
    pub fn delete_tab(&mut self, workspace: &str, id: &str) -> AppResult<bool> {
        api(|| {
            let at = self
                .tab_index(workspace, id)
                .ok_or_else(|| AppError::deleted("the tab no longer exists"))?;
            if self.tabs[at].is_native {
                return Err(AppError::bad_call("native tabs cannot be deleted"));
            }
            self.tabs.remove(at);
            Ok(true)
        })
    }

    /// The tabs shown for a workspace in the active environment and design mode.
    #[must_use]
    pub fn shown_tabs(
        &self,
        workspace: &str,
        environment: Option<&str>,
        mode: &str,
        visible: &dyn Fn(&str) -> bool,
    ) -> Vec<&ToolbarTab> {
        let Some(ws) = self.workspace(workspace) else {
            return Vec::new();
        };
        self.tabs
            .iter()
            .filter(|t| t.asset == ws.asset && t.is_shown(environment, mode, visible))
            .collect()
    }

    // ------------------------------------------------------------------ panels

    /// Every panel.
    #[must_use]
    pub fn all_panels(&self) -> &[ToolbarPanel] {
        &self.panels
    }

    /// The panel with `id` in an asset toolbar.
    #[must_use]
    pub fn panel(&self, asset: &str, id: &str) -> Option<&ToolbarPanel> {
        self.panels.iter().find(|p| p.asset == asset && p.id == id)
    }

    /// The panel with `id` in an asset toolbar, for editing.
    pub fn panel_mut(&mut self, asset: &str, id: &str) -> Option<&mut ToolbarPanel> {
        self.panels
            .iter_mut()
            .find(|p| p.asset == asset && p.id == id)
    }

    /// The panels of a tab in left-to-right order (ids without a panel are skipped).
    #[must_use]
    pub fn tab_panels(&self, tab: &ToolbarTab) -> Vec<&ToolbarPanel> {
        tab.panels
            .iter()
            .filter_map(|id| self.panel(&tab.asset, id))
            .collect()
    }

    /// `ToolbarPanels.add`: a new empty panel in a tab (before or after a position panel,
    /// appended when the position is empty or unknown), or — without a tab — in the
    /// workspace's `ToolsTab`, which is created when missing.
    ///
    /// # Errors
    /// Code 4 for an unknown workspace or tab; code 3 for an id that breaks the id rule or
    /// is used by a panel.
    pub fn add_panel(
        &mut self,
        workspace: &str,
        tab: Option<&str>,
        id: &str,
        name: &str,
        position_id: &str,
        is_before: bool,
    ) -> AppResult<usize> {
        api(|| {
            let ws = self
                .workspace(workspace)
                .ok_or_else(|| AppError::deleted("the workspace no longer exists"))?
                .clone();
            if !is_valid_id(id) {
                return Err(AppError::bad_call(
                    "the id has characters that are not allowed",
                ));
            }
            if self.panels.iter().any(|p| p.id == id) {
                return Err(AppError::bad_call("a panel with this id exists"));
            }
            let tab_id = tab.unwrap_or("ToolsTab");
            if self.tab_index(workspace, tab_id).is_none() {
                if tab.is_some() {
                    return Err(AppError::deleted("the tab no longer exists"));
                }
                self.push_tab(&ws, "ToolsTab", "Tools");
            }
            let at = self
                .tab_index(workspace, tab_id)
                .ok_or_else(|| AppError::internal("the tab vanished"))?;
            let panels = &mut self.tabs[at].panels;
            let pos = if position_id.is_empty() {
                panels.len()
            } else {
                match panels.iter().position(|p| p == position_id) {
                    Some(i) if is_before => i,
                    Some(i) => i + 1,
                    None => panels.len(),
                }
            };
            panels.insert(pos, id.to_owned());
            self.panels.push(ToolbarPanel {
                id: id.to_owned(),
                name: name.to_owned(),
                asset: ws.asset.clone(),
                controls: ToolbarControls::default(),
                promoted: Vec::new(),
                promoted_by_default: Vec::new(),
                is_visible: None,
                related_workspaces: vec![ws.id.clone()],
                product_type: ws.product_type,
                is_native: false,
                is_customized: false,
            });
            Ok(self.panels.len() - 1)
        })
    }

    /// `ToolbarPanel.deleteMe`: removes the panel and its place in every tab.
    ///
    /// # Errors
    /// Code 4 for an unknown panel.
    pub fn delete_panel(&mut self, asset: &str, id: &str) -> AppResult<bool> {
        api(|| {
            let at = self
                .panels
                .iter()
                .position(|p| p.asset == asset && p.id == id)
                .ok_or_else(|| AppError::deleted("the panel no longer exists"))?;
            self.panels.remove(at);
            for t in self.tabs.iter_mut().filter(|t| t.asset == asset) {
                t.panels.retain(|p| p != id);
            }
            Ok(true)
        })
    }

    /// `ToolbarPanel.indexWithinTab`.
    ///
    /// # Errors
    /// Code 3 for a tab id that breaks the id rule or a panel not in the tab.
    pub fn index_within_tab(&self, workspace: &str, panel: &str, tab: &str) -> AppResult<usize> {
        api(|| {
            if !is_valid_id(tab) {
                return Err(AppError::bad_call(
                    "the id has characters that are not allowed",
                ));
            }
            self.tab(workspace, tab)
                .and_then(|t| t.panels.iter().position(|p| p == panel))
                .ok_or_else(|| AppError::bad_call("the panel is not in the tab"))
        })
    }

    // ------------------------------------------------------------------ toolbars

    /// Every free-standing toolbar.
    #[must_use]
    pub fn toolbars(&self) -> &[Toolbar] {
        &self.toolbars
    }

    /// The toolbar with `id`.
    #[must_use]
    pub fn toolbar(&self, id: &str) -> Option<&Toolbar> {
        self.toolbars.iter().find(|t| t.id == id)
    }

    /// The toolbar with `id`, for editing.
    pub fn toolbar_mut(&mut self, id: &str) -> Option<&mut Toolbar> {
        self.toolbars.iter_mut().find(|t| t.id == id)
    }

    /// The main menu bar: one drop-down per menu.
    #[must_use]
    pub const fn menus(&self) -> &ToolbarControls {
        &self.menus
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::last_error;
    use crate::ids::is_uuid_text;
    use crate::uitree::{DEFAULT_LAYOUT, parse};

    fn command(id: &str) -> ToolbarControl {
        ToolbarControl::Command {
            id: id.to_owned(),
            is_promoted: false,
            is_promoted_by_default: false,
            is_visible: true,
        }
    }

    #[test]
    fn control_positions_and_duplicates() {
        let mut c = ToolbarControls::default();
        assert_eq!(c.add_command("a", "", true).unwrap(), 0);
        assert_eq!(c.add_command("b", "", false).unwrap(), 1);
        assert_eq!(c.add_command("c", "a", true).unwrap(), 0);
        assert_eq!(c.add_command("d", "a", false).unwrap(), 2);
        assert_eq!(c.add_command("e", "missing", true).unwrap(), 4);
        let ids: Vec<&str> = c.iter().map(ToolbarControl::id).collect();
        assert_eq!(ids, ["c", "a", "d", "b", "e"]);
        assert!(c.add_command("a", "", true).is_err());
        assert_eq!(last_error().0, 2);
        assert!(c.add_command("", "", true).is_err());
        assert_eq!(last_error().0, 3);
        let s = c.add_separator("", "", true).unwrap();
        assert!(is_uuid_text(c.item(s).unwrap().id()));
        c.add_separator("sep", "", true).unwrap();
        assert!(c.add_separator("sep", "", true).is_err());
        assert_eq!(last_error().0, 3);
        let taken = |id: &str| id == "a";
        assert!(c.add_drop_down("t", "", "a", "", true, &taken).is_err());
        assert_eq!(last_error().0, 3);
        assert!(c.add_drop_down("t", "", "x.y", "", true, &taken).is_err());
        let d = c.add_drop_down("t", "", "", "", true, &taken).unwrap();
        assert!(is_uuid_text(c.item(d).unwrap().id()));
        assert!(
            c.add_split_button("a", &[], true, "a", "", true, &taken)
                .is_err()
        );
        assert_eq!(last_error().0, 2);
        assert!(
            c.add_split_button("", &[], true, "", "", true, &taken)
                .is_err()
        );
        assert_eq!(last_error().0, 3);
        c.add_split_button("a", &["b".into()], true, "split", "", true, &taken)
            .unwrap();
        assert!(c.item(99).is_err());
        assert!(c.delete("split").unwrap());
        assert!(c.delete("split").is_err());
        assert_eq!(last_error().0, 4);
        c.add_drop_down("t", "", "dd", "", true, &taken).unwrap();
        c.drop_down_mut("dd")
            .unwrap()
            .add_command("inner", "", true)
            .unwrap();
        assert!(c.command_ids().contains(&"inner".to_owned()));
    }

    fn panel() -> ToolbarPanel {
        let mut controls = ToolbarControls::default();
        for id in ["a", "b", "c", "d"] {
            controls.items.push(command(id));
        }
        ToolbarPanel {
            id: "P".into(),
            name: "P".into(),
            asset: "X".into(),
            controls,
            promoted: Vec::new(),
            promoted_by_default: Vec::new(),
            is_visible: None,
            related_workspaces: Vec::new(),
            product_type: "DesignProductType".into(),
            is_native: false,
            is_customized: false,
        }
    }

    #[test]
    fn panel_rows_promotion_and_demotion() {
        let mut p = panel();
        assert!(p.promote("a", true, "", true));
        assert!(p.promote("b", false, "", true));
        assert!(p.promote("c", false, "a", true));
        assert!(p.promote("c", false, "", true));
        assert!(!p.promote("zz", false, "", true));
        assert_eq!(p.promoted, ["c", "a", "b"]);
        let vis = |id: &str| id != "a";
        // No back-fill: the hidden "a" leaves a gap and "b" beyond the row stays out.
        assert_eq!(p.row(2, &vis), [Some("c".to_owned()), None]);
        assert!(p.is_shown(&vis));
        let only_b = |id: &str| id == "b";
        // The only visible promoted control lies beyond the row: the panel still shows.
        assert!(p.is_shown(&only_b));
        assert_eq!(p.row(2, &only_b), [None, None]);
        assert!(!p.demote("b", &only_b));
        assert!(p.demote("c", &vis));
        assert!(p.is_customized);
        p.reset_customization();
        assert_eq!(p.promoted, ["a"]);
        assert!(!p.is_customized);
        p.is_visible = Some(false);
        assert!(!p.is_shown(&vis));
        let none = |_: &str| false;
        p.is_visible = None;
        assert!(!p.is_shown(&none));
    }

    #[test]
    fn tab_bar_contextual_restore() {
        let mut bar = TabBar::new();
        bar.sync(&[
            ("A".into(), false),
            ("B".into(), false),
            ("C".into(), false),
        ]);
        assert_eq!(bar.current_id(), Some("A"));
        bar.select(1);
        // A contextual tab becomes current; the old index is remembered.
        bar.sync(&[
            ("A".into(), false),
            ("B".into(), false),
            ("C".into(), false),
            ("S".into(), true),
        ]);
        assert_eq!(bar.current_id(), Some("S"));
        assert_eq!(bar.last_active, 1);
        bar.sync(&[
            ("A".into(), false),
            ("B".into(), false),
            ("C".into(), false),
        ]);
        assert_eq!(bar.current_id(), Some("B"));
        assert_eq!(bar.last_active, -1);
        // A remembered index equal to the last position is not restored.
        bar.select(2);
        bar.sync(&[
            ("A".into(), false),
            ("B".into(), false),
            ("C".into(), false),
            ("S".into(), true),
        ]);
        assert_eq!(bar.last_active, 2);
        bar.select(0);
        // Removing the contextual tab while another is current changes nothing.
        bar.sync(&[
            ("A".into(), false),
            ("B".into(), false),
            ("C".into(), false),
        ]);
        assert_eq!(bar.current_id(), Some("A"));
        assert_eq!(bar.last_active, 2);
    }

    fn design_layout() -> Layout {
        let files = parse(DEFAULT_LAYOUT);
        let mut l = Layout::from_layout(
            &files,
            &[
                "FusionUI/TabToolbar_legacy",
                "FusionUI/DebugPanels",
                "NeuCAMUI/DebugPanels",
                "Commands/Toolbars-new",
            ],
        );
        l.add_native_workspace(
            "FusionSolidEnvironment",
            "Design",
            "DesignProductType",
            "FusionAssetType",
        );
        l.add_native_workspace(
            "FusionRenderEnvironment",
            "Render",
            "DesignProductType",
            "FusionAssetType",
        );
        l
    }

    #[test]
    fn default_design_layout() {
        let l = design_layout();
        let tabs: Vec<&str> = l
            .workspace_tabs("FusionSolidEnvironment")
            .iter()
            .map(|t| t.id.as_str())
            .collect();
        assert_eq!(
            &tabs[..4],
            ["SolidTab", "SurfaceTab", "FormTab", "SheetMetalTab"]
        );
        let solid = l.tab("FusionSolidEnvironment", "SolidTab").unwrap();
        let panels: Vec<&str> = l.tab_panels(solid).iter().map(|p| p.id.as_str()).collect();
        assert_eq!(panels[0], "SolidCreatePanel");
        let vis = |_: &str| false;
        let shown: Vec<&str> = l
            .shown_tabs(
                "FusionSolidEnvironment",
                Some("FusionSolidEnvironment"),
                "PART",
                &vis,
            )
            .iter()
            .map(|t| t.id.as_str())
            .collect();
        assert!(shown.contains(&"SolidTab"));
        assert!(!shown.contains(&"SketchTab"));
        assert!(!shown.contains(&"AssemblyTab"));
        let sketching = |id: &str| id == "SketchStop";
        let shown: Vec<&str> = l
            .shown_tabs(
                "FusionSolidEnvironment",
                Some("FusionSolidEnvironment"),
                "PART",
                &sketching,
            )
            .iter()
            .map(|t| t.id.as_str())
            .collect();
        assert!(shown.contains(&"SketchTab"));
        assert!(
            l.shown_tabs("FusionSolidEnvironment", None, "PART", &vis)
                .is_empty()
        );
        let render: Vec<&str> = l
            .workspace_tabs("FusionRenderEnvironment")
            .iter()
            .map(|t| t.id.as_str())
            .collect();
        assert_eq!(render, ["RenderTab"]);
        assert!(l.toolbar("QAT").is_some());
        assert!(l.toolbar("NavToolbar").is_some());
        assert!(l.menus().count() > 0);
        let sketch = l.panel("FusionAssetType", "SketchCreatePanel").unwrap();
        assert_eq!(sketch.promoted[0], "DrawPolyline");
        assert!(
            sketch
                .controls
                .command_ids()
                .contains(&"CircleTwoPoint".to_owned())
        );
    }

    #[test]
    fn workspace_tab_panel_editing() {
        let mut l = design_layout();
        assert!(
            l.add_tab("FusionSolidEnvironment", "SolidTab", "x")
                .is_err()
        );
        assert!(l.add_tab("FusionSolidEnvironment", "", "x").is_err());
        assert!(l.add_tab("Nope", "T", "x").is_err());
        assert_eq!(last_error().0, 4);
        l.add_tab("FusionSolidEnvironment", "MyTab", "Mine")
            .unwrap();
        l.move_tab("FusionSolidEnvironment", "MyTab", "SolidTab", true)
            .unwrap();
        assert_eq!(l.workspace_tabs("FusionSolidEnvironment")[0].id, "MyTab");
        l.move_tab("FusionSolidEnvironment", "MyTab", "SolidTab", false)
            .unwrap();
        assert_eq!(l.workspace_tabs("FusionSolidEnvironment")[1].id, "MyTab");
        assert!(
            l.move_tab("FusionSolidEnvironment", "MyTab", "NoTab", false)
                .is_err()
        );
        assert!(l.delete_tab("FusionSolidEnvironment", "SolidTab").is_err());
        l.add_panel(
            "FusionSolidEnvironment",
            Some("MyTab"),
            "P1",
            "One",
            "",
            true,
        )
        .unwrap();
        l.add_panel(
            "FusionSolidEnvironment",
            Some("MyTab"),
            "P0",
            "Zero",
            "P1",
            true,
        )
        .unwrap();
        assert_eq!(
            l.tab("FusionSolidEnvironment", "MyTab").unwrap().panels,
            ["P0", "P1"]
        );
        assert_eq!(
            l.index_within_tab("FusionSolidEnvironment", "P1", "MyTab")
                .unwrap(),
            1
        );
        assert!(
            l.index_within_tab("FusionSolidEnvironment", "P1", "a.b")
                .is_err()
        );
        assert!(
            l.add_panel("FusionSolidEnvironment", None, "P1", "dup", "", true)
                .is_err()
        );
        assert!(
            l.add_panel(
                "FusionSolidEnvironment",
                None,
                "SolidCreatePanel",
                "dup",
                "",
                true
            )
            .is_err()
        );
        // Without a tab the panel goes to ToolsTab.
        l.add_panel("FusionSolidEnvironment", None, "Loose", "Loose", "", true)
            .unwrap();
        assert!(
            l.tab("FusionSolidEnvironment", "ToolsTab")
                .unwrap()
                .panels
                .contains(&"Loose".to_owned())
        );
        // In a workspace without ToolsTab, one is created.
        l.add_panel("FusionRenderEnvironment", None, "RLoose", "R", "", true)
            .unwrap();
        assert_eq!(
            l.tab("FusionRenderEnvironment", "ToolsTab").unwrap().panels,
            ["RLoose"]
        );
        l.delete_panel("FusionAssetType", "P0").unwrap();
        assert_eq!(
            l.tab("FusionSolidEnvironment", "MyTab").unwrap().panels,
            ["P1"]
        );
        assert!(l.delete_tab("FusionSolidEnvironment", "MyTab").unwrap());
    }

    #[test]
    fn workspace_activation_and_registry() {
        let mut l = design_layout();
        let all = |_: &Workspace| true;
        l.activate_workspace("FusionSolidEnvironment", &all)
            .unwrap();
        l.activate_workspace("FusionRenderEnvironment", &all)
            .unwrap();
        assert_eq!(
            l.take_notices(),
            [
                WorkspaceNotice::PreActivate("FusionSolidEnvironment".into()),
                WorkspaceNotice::Activated("FusionSolidEnvironment".into()),
                WorkspaceNotice::PreDeactivate("FusionSolidEnvironment".into()),
                WorkspaceNotice::Deactivated("FusionSolidEnvironment".into()),
                WorkspaceNotice::PreActivate("FusionRenderEnvironment".into()),
                WorkspaceNotice::Activated("FusionRenderEnvironment".into()),
            ]
        );
        let none = |_: &Workspace| false;
        assert!(
            l.activate_workspace("FusionSolidEnvironment", &none)
                .is_err()
        );
        assert_eq!(last_error().0, 3);
        assert!(l.activate_workspace("Nope", &all).is_err());
        assert!(l.add_workspace("BadProduct", "W", "W", "").is_err());
        assert!(
            l.add_workspace("DesignProductType", "W", "W", "no-such-folder")
                .is_err()
        );
        let dir = std::env::temp_dir().join(format!("cw-app-ws-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("49X31.png"), b"x").unwrap();
        std::fs::write(dir.join("98x62.png"), b"x").unwrap();
        let folder = dir.to_string_lossy().into_owned();
        l.add_workspace("DesignProductType", "MyWs", "Mine", &folder)
            .unwrap();
        assert!(
            l.add_workspace("DesignProductType", "MyWs", "Mine", &folder)
                .is_err()
        );
        assert!(
            l.add_workspace("DesignProductType", "a.b", "Mine", &folder)
                .is_err()
        );
        assert_eq!(
            l.workspaces_by_product_type("DesignProductType")
                .unwrap()
                .len(),
            3
        );
        assert!(l.workspaces_by_product_type("Bad").is_err());
        assert!(l.delete_workspace("FusionSolidEnvironment").is_err());
        assert!(l.delete_workspace("FusionRenderEnvironment").is_err());
        l.activate_workspace("MyWs", &all).unwrap();
        assert!(l.delete_workspace("MyWs").is_err());
        l.deactivate_workspace();
        assert_eq!(l.active_workspace(), None);
        assert!(l.delete_workspace("MyWs").unwrap());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
