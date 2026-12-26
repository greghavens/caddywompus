//! Command definitions and the command lifecycle (core-app-ui.md §6.2, §6.4, §2.4).
//!
//! A [`CommandDefinitions`] registry holds every definition — the application's own (native)
//! ones and those added by scripts and add-ins — in creation order. Ids follow the shared id
//! rule and are unique across all definitions (toolbar drop-downs and split buttons share the
//! id space).
//!
//! A [`CommandManager`] runs one command at a time. Starting a definition fires the global
//! `commandStarting` (which may cancel), creates a [`Command`], calls the definition's
//! behaviour `created` hook (`commandCreated`), then:
//!
//! * with no inputs: an auto-executing command executes and ends at once; otherwise it stays
//!   active without executing;
//! * with inputs: the inputs are validated; when valid a preview runs, then `activate`.
//!
//! Each input change fires `input_changed`, rolls back the previous preview, validates and
//! previews again. Confirming (`do_execute(true)`) fires `deactivate`, validates and, when
//! valid, either keeps the last preview marked as the valid result or rolls it back and fires
//! `execute`; a failed execute aborts the transaction. `destroy` follows with the termination
//! reason. Everything a command does in `execute` becomes one undo step of the host.
//!
//! The idle command is `SelectCommand`: when no other command runs it is the active command.

use std::cell::RefCell;
use std::path::Path;
use std::rc::Rc;

use crate::error::{AppError, AppResult, api};
use crate::ids::is_valid_id;
use crate::inputs::{CommandInputs, DropDownStyle, InputId, ListItems, ListKind};

/// The id of the always-running select command.
pub const SELECT_COMMAND_ID: &str = "SelectCommand";

/// `ListControlDisplayTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ListControlDisplayType {
    /// `CheckBoxListType` (0): several items may be checked; each click runs the command.
    CheckBox = 0,
    /// `RadioButtonlistType` (1): one item.
    RadioButton = 1,
    /// `StandardListType` (2): one item.
    Standard = 2,
}

impl ListControlDisplayType {
    /// The enumerator of a raw value.
    ///
    /// # Errors
    /// Code 3 for a value without an enumerator.
    pub fn from_value(v: i32) -> AppResult<Self> {
        match v {
            0 => Ok(Self::CheckBox),
            1 => Ok(Self::RadioButton),
            2 => Ok(Self::Standard),
            _ => Err(AppError::bad_call("unknown list display type")),
        }
    }
}

/// `CommandTerminationReason`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TerminationReason {
    /// `UnknownTerminationReason` (0).
    Unknown = 0,
    /// `CompletedTerminationReason` (1).
    Completed = 1,
    /// `CancelledTerminationReason` (2).
    Cancelled = 2,
    /// `AbortedTerminationReason` (3).
    Aborted = 3,
    /// `PreEmptedTerminationReason` (4).
    PreEmpted = 4,
    /// `SessionEndingTerminationReason` (5).
    SessionEnding = 5,
}

/// The control kind of a definition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ControlKind {
    /// `ButtonControlDefinition`.
    Button,
    /// `CheckBoxControlDefinition`.
    CheckBox {
        /// Checked.
        is_checked: bool,
    },
    /// `ListControlDefinition`.
    List {
        /// The items.
        items: ListItems,
        /// The display type.
        display_type: ListControlDisplayType,
        /// The last clicked item (check-box lists) or the current item (radio lists).
        last_selected: Option<usize>,
    },
}

/// What a command does: the hooks the manager calls during its lifecycle. Every hook has a
/// do-nothing default; `validate` defaults to valid.
pub trait CommandBehavior<H> {
    /// `commandCreated`: create the inputs and set the flags.
    fn created(&mut self, _command: &mut Command) {}
    /// `activate`.
    fn activate(&mut self, _command: &mut Command, _host: &mut H) {}
    /// `deactivate`.
    fn deactivate(&mut self, _command: &mut Command, _host: &mut H) {}
    /// `validateInputs`: whether the inputs are valid (the inputs' own validity is checked
    /// first).
    fn validate(&mut self, _command: &Command) -> bool {
        true
    }
    /// `inputChanged`.
    fn input_changed(&mut self, _command: &mut Command, _input: InputId, _host: &mut H) {}
    /// `executePreview`: may change the host; set `args.is_valid_result` to keep the
    /// preview as the final result.
    fn preview(&mut self, _command: &mut Command, _host: &mut H, _args: &mut CommandEventArgs) {}
    /// `execute`: the changes become one undo step; set `args.execute_failed` to abort.
    fn execute(&mut self, _command: &mut Command, _host: &mut H, _args: &mut CommandEventArgs) {}
    /// `destroy`.
    fn destroy(&mut self, _command: &Command, _reason: TerminationReason) {}
}

/// A shared behaviour.
pub type Behavior<H> = Rc<RefCell<dyn CommandBehavior<H>>>;

/// The arguments of `execute` and `executePreview`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct CommandEventArgs {
    /// `execute` only: abort the transaction.
    pub execute_failed: bool,
    /// `execute` only: the message shown for the failure.
    pub execute_failed_message: String,
    /// `executePreview` only: keep the preview as the final result.
    pub is_valid_result: bool,
}

/// One command definition.
pub struct CommandDefinition<H> {
    /// The id.
    pub id: String,
    /// The visible name.
    pub name: String,
    /// The tooltip.
    pub tooltip: String,
    /// The icon folder ("" for the default icon).
    pub resource_folder: String,
    /// The tool clip image.
    pub tool_clip_filename: String,
    /// Whether it is the application's own.
    pub is_native: bool,
    /// Enabled (propagates to every control of the definition).
    pub is_enabled: bool,
    /// Visible (propagates to every control of the definition).
    pub is_visible: bool,
    /// The control kind.
    pub control: ControlKind,
    /// Whether it runs as a child of another command.
    pub is_sub_command: bool,
    /// The parents a sub-command may attach to (empty: any).
    pub allowed_parents: Vec<String>,
    /// The behaviour; `None` for definitions that do nothing when run.
    pub behavior: Option<Behavior<H>>,
}

impl<H> std::fmt::Debug for CommandDefinition<H> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CommandDefinition")
            .field("id", &self.id)
            .field("name", &self.name)
            .field("is_native", &self.is_native)
            .field("control", &self.control)
            .finish_non_exhaustive()
    }
}

/// Every command definition, in creation order.
pub struct CommandDefinitions<H> {
    defs: Vec<CommandDefinition<H>>,
}

impl<H> Default for CommandDefinitions<H> {
    fn default() -> Self {
        Self { defs: Vec::new() }
    }
}

impl<H> std::fmt::Debug for CommandDefinitions<H> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_list()
            .entries(self.defs.iter().map(|d| &d.id))
            .finish()
    }
}

fn check_folder(folder: &str) -> AppResult<()> {
    if folder.is_empty() || Path::new(folder).is_dir() {
        Ok(())
    } else {
        Err(AppError::bad_call("the resource folder cannot be found"))
    }
}

impl<H> CommandDefinitions<H> {
    /// An empty registry.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Whether an id is used by a definition.
    #[must_use]
    pub fn contains(&self, id: &str) -> bool {
        self.defs.iter().any(|d| d.id == id)
    }

    fn check_new(&self, id: &str, folder: &str) -> AppResult<()> {
        if !is_valid_id(id) {
            return Err(AppError::bad_call(
                "the id has characters that are not allowed",
            ));
        }
        if self.contains(id) {
            return Err(AppError::bad_call(
                "a command definition with this id exists",
            ));
        }
        check_folder(folder)
    }

    fn push(&mut self, def: CommandDefinition<H>) -> usize {
        self.defs.push(def);
        self.defs.len() - 1
    }

    fn base(
        id: &str,
        name: &str,
        tooltip: &str,
        folder: &str,
        control: ControlKind,
    ) -> CommandDefinition<H> {
        CommandDefinition {
            id: id.to_owned(),
            name: name.to_owned(),
            tooltip: tooltip.to_owned(),
            resource_folder: folder.to_owned(),
            tool_clip_filename: String::new(),
            is_native: false,
            is_enabled: true,
            is_visible: true,
            control,
            is_sub_command: false,
            allowed_parents: Vec::new(),
            behavior: None,
        }
    }

    /// `addButtonDefinition`.
    ///
    /// # Errors
    /// Code 3 for an id that breaks the id rule or is in use, or a folder that cannot be
    /// found.
    pub fn add_button_definition(
        &mut self,
        id: &str,
        name: &str,
        tooltip: &str,
        resource_folder: &str,
    ) -> AppResult<usize> {
        api(|| {
            self.check_new(id, resource_folder)?;
            Ok(self.push(Self::base(
                id,
                name,
                tooltip,
                resource_folder,
                ControlKind::Button,
            )))
        })
    }

    /// `addCheckBoxDefinition`.
    ///
    /// # Errors
    /// As [`CommandDefinitions::add_button_definition`].
    pub fn add_check_box_definition(
        &mut self,
        id: &str,
        name: &str,
        tooltip: &str,
        is_checked: bool,
    ) -> AppResult<usize> {
        api(|| {
            self.check_new(id, "")?;
            Ok(self.push(Self::base(
                id,
                name,
                tooltip,
                "",
                ControlKind::CheckBox { is_checked },
            )))
        })
    }

    /// `addListDefinition`.
    ///
    /// # Errors
    /// As [`CommandDefinitions::add_button_definition`].
    pub fn add_list_definition(
        &mut self,
        id: &str,
        name: &str,
        display_type: ListControlDisplayType,
        resource_folder: &str,
    ) -> AppResult<usize> {
        api(|| {
            self.check_new(id, resource_folder)?;
            let kind = match display_type {
                ListControlDisplayType::CheckBox => ListKind::DropDown(DropDownStyle::CheckBox),
                _ => ListKind::DropDown(DropDownStyle::TextList),
            };
            Ok(self.push(Self::base(
                id,
                name,
                "",
                resource_folder,
                ControlKind::List {
                    items: ListItems::of_kind(kind),
                    display_type,
                    last_selected: None,
                },
            )))
        })
    }

    /// Registers one of the application's own definitions with its behaviour.
    ///
    /// # Errors
    /// As [`CommandDefinitions::add_button_definition`].
    pub fn add_native(
        &mut self,
        id: &str,
        name: &str,
        tooltip: &str,
        behavior: Option<Behavior<H>>,
    ) -> AppResult<usize> {
        api(|| {
            self.check_new(id, "")?;
            let mut def = Self::base(id, name, tooltip, "", ControlKind::Button);
            def.is_native = true;
            def.behavior = behavior;
            Ok(self.push(def))
        })
    }

    /// The number of definitions.
    #[must_use]
    pub fn count(&self) -> usize {
        self.defs.len()
    }

    /// The definition at `index`.
    ///
    /// # Errors
    /// Code 3 for an index at or beyond the count.
    pub fn item(&self, index: usize) -> AppResult<&CommandDefinition<H>> {
        api(|| {
            self.defs
                .get(index)
                .ok_or_else(|| AppError::bad_call("the index is out of range"))
        })
    }

    /// The definition with `id`; `None` for an unknown id.
    ///
    /// # Errors
    /// Code 3 for an empty id.
    pub fn item_by_id(&self, id: &str) -> AppResult<Option<&CommandDefinition<H>>> {
        api(|| {
            if id.is_empty() {
                return Err(AppError::bad_call("the id is empty"));
            }
            Ok(self.defs.iter().find(|d| d.id == id))
        })
    }

    /// The definition with `id`, for editing.
    #[must_use]
    pub fn get_mut(&mut self, id: &str) -> Option<&mut CommandDefinition<H>> {
        self.defs.iter_mut().find(|d| d.id == id)
    }

    /// The definition with `id`.
    #[must_use]
    pub fn get(&self, id: &str) -> Option<&CommandDefinition<H>> {
        self.defs.iter().find(|d| d.id == id)
    }

    /// Sets the behaviour of a definition (what `commandCreated` connects).
    ///
    /// # Errors
    /// Code 4 for an unknown definition.
    pub fn set_behavior(&mut self, id: &str, behavior: Behavior<H>) -> AppResult<bool> {
        api(|| {
            let def = self
                .get_mut(id)
                .ok_or_else(|| AppError::deleted("the definition no longer exists"))?;
            def.behavior = Some(behavior);
            Ok(true)
        })
    }

    /// Sets a definition's icon folder.
    ///
    /// # Errors
    /// Code 4 for an unknown definition; code 3 for a folder that cannot be found.
    pub fn set_resource_folder(&mut self, id: &str, folder: &str) -> AppResult<bool> {
        api(|| {
            check_folder(folder)?;
            let def = self
                .get_mut(id)
                .ok_or_else(|| AppError::deleted("the definition no longer exists"))?;
            folder.clone_into(&mut def.resource_folder);
            Ok(true)
        })
    }

    /// Sets the parents a sub-command may attach to.
    ///
    /// # Errors
    /// Code 4 for an unknown definition; code 3 for a native one.
    pub fn set_allowed_parents(&mut self, id: &str, parents: Vec<String>) -> AppResult<bool> {
        api(|| {
            let def = self
                .get_mut(id)
                .ok_or_else(|| AppError::deleted("the definition no longer exists"))?;
            if def.is_native {
                return Err(AppError::bad_call("native definitions cannot be changed"));
            }
            def.allowed_parents = parents;
            Ok(true)
        })
    }

    /// Whether the definition can run with `parent` as the running command: a sub-command
    /// with a non-empty parent list needs its parent in the list.
    #[must_use]
    pub fn is_applicable(&self, id: &str, parent: Option<&str>) -> bool {
        self.get(id).is_some_and(|d| {
            !d.is_sub_command
                || d.allowed_parents.is_empty()
                || parent.is_some_and(|p| d.allowed_parents.iter().any(|a| a == p))
        })
    }

    /// `deleteMe` of a definition.
    ///
    /// # Errors
    /// Code 4 for an unknown definition; code 3 for a native one.
    pub fn delete(&mut self, id: &str) -> AppResult<bool> {
        api(|| {
            let at = self
                .defs
                .iter()
                .position(|d| d.id == id)
                .ok_or_else(|| AppError::deleted("the definition no longer exists"))?;
            if self.defs[at].is_native {
                return Err(AppError::bad_call("native definitions cannot be deleted"));
            }
            self.defs.remove(at);
            Ok(true)
        })
    }

    /// The ids in creation order.
    pub fn ids(&self) -> impl Iterator<Item = &str> {
        self.defs.iter().map(|d| d.id.as_str())
    }
}

/// One running command.
#[derive(Debug)]
pub struct Command {
    definition_id: String,
    /// The inputs.
    pub inputs: CommandInputs,
    /// Whether the confirm button is shown.
    pub is_ok_button_visible: bool,
    /// The confirm caption override ("" for the default).
    pub ok_button_text: String,
    /// The cancel caption override ("" for the default).
    pub cancel_button_text: String,
    /// Offered by repeat-last-command.
    pub is_repeatable: bool,
    /// Executes when another command pre-empts it (if its inputs are valid).
    pub is_executed_when_pre_empted: bool,
    /// Executes at once when it has no inputs.
    pub is_auto_execute: bool,
    /// Asks about pending occurrence moves.
    pub is_position_dependent: bool,
    /// One selection set shared by every selection input.
    pub has_distinct_selection_sets: bool,
    /// The help file ("" for none).
    pub help_file: String,
    /// The dialog's initial size.
    pub dialog_initial_size: Option<(i32, i32)>,
    /// The dialog's minimum size.
    pub dialog_minimum_size: Option<(i32, i32)>,
    /// The forced dialog size (height 0 fits the inputs).
    pub dialog_size: Option<(i32, i32)>,
    /// The custom cursor: PNG file and hot spot.
    pub cursor: Option<(String, i32, i32)>,
    /// The timeline entry being edited, as its token.
    pub editing_feature: Option<String>,
    began: bool,
    dispatching: u32,
}

impl Command {
    fn new(definition_id: &str, inputs: CommandInputs) -> Self {
        Self {
            definition_id: definition_id.to_owned(),
            inputs,
            is_ok_button_visible: true,
            ok_button_text: String::new(),
            cancel_button_text: String::new(),
            is_repeatable: true,
            is_executed_when_pre_empted: true,
            is_auto_execute: true,
            is_position_dependent: false,
            has_distinct_selection_sets: false,
            help_file: String::new(),
            dialog_initial_size: None,
            dialog_minimum_size: None,
            dialog_size: None,
            cursor: None,
            editing_feature: None,
            began: false,
            dispatching: 0,
        }
    }

    /// The id of the definition this command runs.
    #[must_use]
    pub fn definition_id(&self) -> &str {
        &self.definition_id
    }

    /// `setDialogInitialSize`.
    ///
    /// # Errors
    /// Code 3 for a width or height below 1.
    pub fn set_dialog_initial_size(&mut self, w: i32, h: i32) -> AppResult<bool> {
        api(|| {
            positive(w, h, 1)?;
            self.dialog_initial_size = Some((w, h));
            Ok(true)
        })
    }

    /// `setDialogMinimumSize`.
    ///
    /// # Errors
    /// Code 3 for a width or height below 1.
    pub fn set_dialog_minimum_size(&mut self, w: i32, h: i32) -> AppResult<bool> {
        api(|| {
            positive(w, h, 1)?;
            self.dialog_minimum_size = Some((w, h));
            Ok(true)
        })
    }

    /// `setDialogSize`: stored for the dialog; returns whether a dialog already exists (it
    /// does once the command has begun).
    ///
    /// # Errors
    /// Code 3 for a width below 1 or a negative height.
    pub fn set_dialog_size(&mut self, w: i32, h: i32) -> AppResult<bool> {
        api(|| {
            positive(w, h, 0)?;
            self.dialog_size = Some((w, h));
            Ok(self.began)
        })
    }

    /// `helpFile` setter: refused once the command has begun and for a file that does not
    /// exist.
    ///
    /// # Errors
    /// Code 3.
    pub fn set_help_file(&mut self, file: &str) -> AppResult<bool> {
        api(|| {
            if self.began {
                return Err(AppError::bad_call(
                    "the help file is set while the command is created",
                ));
            }
            if !file.is_empty() && !Path::new(file).is_file() {
                return Err(AppError::bad_call("the help file cannot be found"));
            }
            file.clone_into(&mut self.help_file);
            Ok(true)
        })
    }

    /// `setCursor`: "" resets; otherwise an existing PNG. Negative hot-spot coordinates
    /// become zero.
    ///
    /// # Errors
    /// Code 3 for a file that is not an existing PNG.
    pub fn set_cursor(&mut self, png: &str, x: i32, y: i32) -> AppResult<bool> {
        api(|| {
            if png.is_empty() {
                self.cursor = None;
                return Ok(true);
            }
            let p = Path::new(png);
            if !p.is_file() || !p.extension().is_some_and(|e| e.eq_ignore_ascii_case("png")) {
                return Err(AppError::bad_call(
                    "the cursor must be an existing PNG file",
                ));
            }
            self.cursor = Some((png.to_owned(), x.max(0), y.max(0)));
            Ok(true)
        })
    }
}

fn positive(w: i32, h: i32, min_h: i32) -> AppResult<()> {
    if w < 1 {
        return Err(AppError::bad_call("the width must be at least 1"));
    }
    if h < min_h {
        return Err(AppError::bad_call("the height is too small"));
    }
    Ok(())
}

/// What a running command's transaction does to its host: a mark of the current state,
/// rolling back to a mark, and committing everything since a mark as one undo step.
pub trait CommandHost {
    /// The current state.
    fn mark(&mut self) -> usize;
    /// Undoes everything since `mark`.
    fn rollback_to(&mut self, mark: usize);
    /// Makes everything since `mark` one undo step labelled `label`.
    fn commit_since(&mut self, mark: usize, label: &str);
    /// The unit context and display settings the command's inputs use.
    fn input_settings(&self) -> (cw_units::UnitContext, cw_units::DisplaySettings) {
        Default::default()
    }
}

/// The global command notifications (`commandStarting`, `commandCreated`,
/// `commandTerminated`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CommandNotice {
    /// A command is about to start.
    Starting(String),
    /// A command was created.
    Created(String),
    /// A command ended.
    Terminated(String, TerminationReason),
}

/// The running command and its state.
struct Running<H> {
    command: Command,
    behavior: Option<Behavior<H>>,
    mark: usize,
    preview_valid_result: bool,
    previewed: bool,
    label: String,
}

/// A `commandStarting` hook: given the command id, returns true to cancel the start.
pub type StartingHook = Box<dyn FnMut(&str) -> bool>;

/// Runs commands one at a time.
pub struct CommandManager<H> {
    running: Option<Running<H>>,
    /// The global notifications, oldest first (drained by the application).
    notices: Vec<CommandNotice>,
    /// A starting hook: returning true cancels the start (`isCanceled`).
    starting: Option<StartingHook>,
    /// The id of the last command that completed and is repeatable.
    last_repeatable: Option<String>,
}

impl<H> Default for CommandManager<H> {
    fn default() -> Self {
        Self {
            running: None,
            notices: Vec::new(),
            starting: None,
            last_repeatable: None,
        }
    }
}

impl<H: CommandHost> std::fmt::Debug for CommandManager<H> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CommandManager")
            .field("active", &self.active_command())
            .finish_non_exhaustive()
    }
}

impl<H: CommandHost> CommandManager<H> {
    /// A manager with the select command idle.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The id of the running command, or `SelectCommand` when idle.
    #[must_use]
    pub fn active_command(&self) -> &str {
        self.running
            .as_ref()
            .map_or(SELECT_COMMAND_ID, |r| r.command.definition_id())
    }

    /// The running command.
    #[must_use]
    pub fn command(&self) -> Option<&Command> {
        self.running.as_ref().map(|r| &r.command)
    }

    /// The running command, for editing its inputs.
    pub fn command_mut(&mut self) -> Option<&mut Command> {
        self.running.as_mut().map(|r| &mut r.command)
    }

    /// The id offered by repeat-last-command.
    #[must_use]
    pub fn last_repeatable(&self) -> Option<&str> {
        self.last_repeatable.as_deref()
    }

    /// Installs the `commandStarting` hook (returning true cancels).
    pub fn set_starting_hook(&mut self, hook: impl FnMut(&str) -> bool + 'static) {
        self.starting = Some(Box::new(hook));
    }

    /// Takes the global notifications recorded since the last call.
    pub fn take_notices(&mut self) -> Vec<CommandNotice> {
        std::mem::take(&mut self.notices)
    }

    /// Starts a definition (`CommandDefinition.execute`, or a click on its control). A
    /// running command is pre-empted first. Returns false when `commandStarting` cancelled.
    ///
    /// # Errors
    /// Code 4 for an unknown definition; code 3 for a sub-command definition or a call from
    /// inside one of the running command's events.
    pub fn start(
        &mut self,
        defs: &mut CommandDefinitions<H>,
        id: &str,
        host: &mut H,
    ) -> AppResult<bool> {
        api(|| {
            let def = defs
                .get_mut(id)
                .ok_or_else(|| AppError::deleted("the definition no longer exists"))?;
            if def.is_sub_command {
                return Err(AppError::bad_call(
                    "a sub-command definition cannot be executed",
                ));
            }
            if self
                .running
                .as_ref()
                .is_some_and(|r| r.command.dispatching > 0)
            {
                return Err(AppError::bad_call(
                    "a command cannot start inside a command event",
                ));
            }
            self.notices.push(CommandNotice::Starting(id.to_owned()));
            if let Some(hook) = self.starting.as_mut()
                && hook(id)
            {
                return Ok(false);
            }
            if let ControlKind::CheckBox { is_checked } = &mut def.control {
                *is_checked = !*is_checked;
            }
            let behavior = def.behavior.clone();
            let label = def.name.clone();
            self.pre_empt(host);
            let (ctx, display) = host.input_settings();
            let mut command = Command::new(id, CommandInputs::new(ctx, display));
            if let Some(b) = &behavior {
                b.borrow_mut().created(&mut command);
            }
            command.began = true;
            self.notices.push(CommandNotice::Created(id.to_owned()));
            let mark = host.mark();
            self.running = Some(Running {
                command,
                behavior,
                mark,
                preview_valid_result: false,
                previewed: false,
                label,
            });
            let no_inputs = self
                .running
                .as_ref()
                .is_some_and(|r| r.command.inputs.count() == 0);
            if no_inputs {
                if self
                    .running
                    .as_ref()
                    .is_some_and(|r| r.command.is_auto_execute)
                {
                    self.finish(host, true, TerminationReason::Completed);
                } else {
                    self.with(host, |b, c, h| b.activate(c, h));
                }
                return Ok(true);
            }
            self.refresh_preview(host);
            self.with(host, |b, c, h| b.activate(c, h));
            Ok(true)
        })
    }

    /// Calls a hook of the running command's behaviour with the dispatch counter raised.
    fn with(
        &mut self,
        host: &mut H,
        f: impl FnOnce(&mut dyn CommandBehavior<H>, &mut Command, &mut H),
    ) {
        let Some(r) = self.running.as_mut() else {
            return;
        };
        let Some(b) = r.behavior.clone() else {
            return;
        };
        r.command.dispatching += 1;
        f(&mut *b.borrow_mut(), &mut r.command, host);
        r.command.dispatching -= 1;
    }

    fn valid(&mut self) -> bool {
        let Some(r) = self.running.as_mut() else {
            return false;
        };
        if !r.command.inputs.are_valid() {
            return false;
        }
        let Some(b) = r.behavior.clone() else {
            return true;
        };
        r.command.dispatching += 1;
        let ok = b.borrow_mut().validate(&r.command);
        r.command.dispatching -= 1;
        ok
    }

    /// Rolls back the last preview and runs a new one when the inputs are valid.
    fn refresh_preview(&mut self, host: &mut H) {
        if let Some(r) = self.running.as_mut()
            && r.previewed
        {
            host.rollback_to(r.mark);
            r.previewed = false;
            r.preview_valid_result = false;
        }
        if !self.valid() {
            return;
        }
        let mut args = CommandEventArgs::default();
        self.with(host, |b, c, h| b.preview(c, h, &mut args));
        if let Some(r) = self.running.as_mut() {
            r.previewed = true;
            r.preview_valid_result = args.is_valid_result;
        }
    }

    /// Reports an input change made by the user (`inputChanged`, then a new preview).
    pub fn input_changed(&mut self, input: InputId, host: &mut H) {
        self.with(host, |b, c, h| b.input_changed(c, input, h));
        self.refresh_preview(host);
    }

    /// `doExecutePreview`.
    pub fn do_execute_preview(&mut self, host: &mut H) -> bool {
        if self.running.is_none() {
            return false;
        }
        self.refresh_preview(host);
        true
    }

    /// Executes when valid: keeps a preview marked as the valid result, otherwise rolls the
    /// preview back and fires `execute`. Returns whether a step was committed.
    fn execute_step(&mut self, host: &mut H) -> bool {
        if !self.valid() {
            return false;
        }
        let Some(r) = self.running.as_mut() else {
            return false;
        };
        if !(r.previewed && r.preview_valid_result) {
            if r.previewed {
                host.rollback_to(r.mark);
                r.previewed = false;
            }
            let mut args = CommandEventArgs::default();
            self.with(host, |b, c, h| b.execute(c, h, &mut args));
            if args.execute_failed {
                if let Some(r) = self.running.as_mut() {
                    host.rollback_to(r.mark);
                }
                return false;
            }
        }
        let Some(r) = self.running.as_mut() else {
            return false;
        };
        host.commit_since(r.mark, &r.label);
        r.mark = host.mark();
        r.previewed = false;
        r.preview_valid_result = false;
        true
    }

    /// `doExecute(terminate)`: with `terminate` the command confirms and ends; without, it
    /// executes one step and keeps running.
    ///
    /// # Errors
    /// Code 3 for `terminate` from inside one of the command's own events.
    pub fn do_execute(&mut self, terminate: bool, host: &mut H) -> AppResult<bool> {
        api(|| {
            let Some(r) = self.running.as_ref() else {
                return Ok(false);
            };
            if terminate {
                if r.command.dispatching > 0 {
                    return Err(AppError::bad_call(
                        "a command cannot end from inside its own events",
                    ));
                }
                self.finish(host, false, TerminationReason::Completed);
            } else {
                self.execute_step(host);
            }
            Ok(true)
        })
    }

    /// Confirms the dialog (the OK button).
    pub fn ok(&mut self, host: &mut H) -> bool {
        self.do_execute(true, host).unwrap_or(false)
    }

    /// Cancels the running command: the preview is rolled back and the command ends.
    pub fn cancel(&mut self, host: &mut H) -> bool {
        let Some(r) = self.running.as_mut() else {
            return false;
        };
        host.rollback_to(r.mark);
        r.previewed = false;
        self.end(host, TerminationReason::Cancelled, true);
        true
    }

    /// `terminateActiveCommand`.
    pub fn terminate(&mut self, host: &mut H) -> bool {
        self.cancel(host)
    }

    /// Pre-empts the running command when another starts: it executes as if confirmed when
    /// it executes on pre-emption and its inputs are valid, otherwise its preview is undone.
    fn pre_empt(&mut self, host: &mut H) {
        let Some(r) = self.running.as_mut() else {
            return;
        };
        if r.command.is_executed_when_pre_empted {
            self.with(host, |b, c, h| b.deactivate(c, h));
            self.execute_step(host);
        } else {
            self.with(host, |b, c, h| b.deactivate(c, h));
        }
        if let Some(r) = self.running.as_mut() {
            host.rollback_to(r.mark);
        }
        self.end(host, TerminationReason::PreEmpted, false);
    }

    fn finish(&mut self, host: &mut H, auto: bool, reason: TerminationReason) {
        if !auto {
            self.with(host, |b, c, h| b.deactivate(c, h));
        }
        self.execute_step(host);
        if let Some(r) = self.running.as_mut() {
            host.rollback_to(r.mark);
        }
        self.end(host, reason, false);
    }

    fn end(&mut self, host: &mut H, reason: TerminationReason, deactivate: bool) {
        if deactivate {
            self.with(host, |b, c, h| b.deactivate(c, h));
        }
        let Some(r) = self.running.take() else {
            return;
        };
        if let Some(b) = &r.behavior {
            b.borrow_mut().destroy(&r.command, reason);
        }
        if reason == TerminationReason::Completed && r.command.is_repeatable {
            self.last_repeatable = Some(r.command.definition_id.clone());
        }
        self.notices
            .push(CommandNotice::Terminated(r.command.definition_id, reason));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::last_error;
    use crate::values::ValueInput;

    /// A host whose state is a list of applied edits; one commit is one undo step.
    #[derive(Default)]
    struct Host {
        edits: Vec<String>,
        steps: Vec<(String, usize)>,
    }

    impl CommandHost for Host {
        fn mark(&mut self) -> usize {
            self.edits.len()
        }
        fn rollback_to(&mut self, mark: usize) {
            self.edits.truncate(mark);
        }
        fn commit_since(&mut self, mark: usize, label: &str) {
            self.steps.push((label.to_owned(), self.edits.len() - mark));
        }
    }

    #[derive(Default)]
    struct Trace {
        log: Vec<String>,
        valid: bool,
        valid_result: bool,
        fail: bool,
        make_input: bool,
        auto: bool,
    }

    impl CommandBehavior<Host> for Trace {
        fn created(&mut self, c: &mut Command) {
            self.log.push("created".into());
            if self.make_input {
                c.inputs
                    .add_value_input(None, "len", "Length", "cm", &ValueInput::by_real(1.0))
                    .unwrap();
            }
            c.is_auto_execute = self.auto;
        }
        fn activate(&mut self, _: &mut Command, _: &mut Host) {
            self.log.push("activate".into());
        }
        fn deactivate(&mut self, _: &mut Command, _: &mut Host) {
            self.log.push("deactivate".into());
        }
        fn validate(&mut self, _: &Command) -> bool {
            self.log.push("validate".into());
            self.valid
        }
        fn input_changed(&mut self, _: &mut Command, _: InputId, _: &mut Host) {
            self.log.push("changed".into());
        }
        fn preview(&mut self, _: &mut Command, h: &mut Host, a: &mut CommandEventArgs) {
            self.log.push("preview".into());
            h.edits.push("preview".into());
            a.is_valid_result = self.valid_result;
        }
        fn execute(&mut self, _: &mut Command, h: &mut Host, a: &mut CommandEventArgs) {
            self.log.push("execute".into());
            h.edits.push("a".into());
            h.edits.push("b".into());
            a.execute_failed = self.fail;
        }
        fn destroy(&mut self, _: &Command, r: TerminationReason) {
            self.log.push(format!("destroy {}", r as i32));
        }
    }

    fn setup(t: Trace) -> (CommandDefinitions<Host>, Rc<RefCell<Trace>>) {
        let mut defs = CommandDefinitions::new();
        defs.add_button_definition("cmd", "Cmd", "tip", "").unwrap();
        let t = Rc::new(RefCell::new(t));
        defs.set_behavior("cmd", t.clone()).unwrap();
        (defs, t)
    }

    #[test]
    fn definition_registry_rules() {
        let mut defs: CommandDefinitions<Host> = CommandDefinitions::new();
        assert_eq!(
            defs.add_button_definition("a b-c_1", "A", "", "").unwrap(),
            0
        );
        assert!(defs.add_button_definition("a b-c_1", "A", "", "").is_err());
        assert_eq!(last_error().0, 3);
        assert!(defs.add_button_definition("a.b", "A", "", "").is_err());
        assert!(
            defs.add_button_definition("x", "A", "", "no/such/folder")
                .is_err()
        );
        defs.add_button_definition("", "Empty", "", "").unwrap();
        defs.add_check_box_definition("chk", "C", "", true).unwrap();
        defs.add_list_definition("lst", "L", ListControlDisplayType::RadioButton, "")
            .unwrap();
        defs.add_native("SelectCommand", "Select", "", None)
            .unwrap();
        assert_eq!(defs.count(), 5);
        assert!(defs.item(5).is_err());
        assert!(defs.item_by_id("").is_err());
        assert!(defs.item_by_id("zzz").unwrap().is_none());
        assert!(defs.delete("SelectCommand").is_err());
        assert!(defs.delete("chk").unwrap());
        assert!(defs.delete("chk").is_err());
        assert_eq!(last_error().0, 4);
        assert!(defs.set_allowed_parents("SelectCommand", vec![]).is_err());
        assert_eq!(
            defs.ids().collect::<Vec<_>>(),
            ["a b-c_1", "", "lst", "SelectCommand"]
        );
        assert!(ListControlDisplayType::from_value(3).is_err());
        assert_eq!(
            ListControlDisplayType::from_value(1).unwrap(),
            ListControlDisplayType::RadioButton
        );
    }

    #[test]
    fn sub_command_applicability() {
        let mut defs: CommandDefinitions<Host> = CommandDefinitions::new();
        defs.add_button_definition("sub", "S", "", "").unwrap();
        defs.get_mut("sub").unwrap().is_sub_command = true;
        assert!(defs.is_applicable("sub", None));
        defs.set_allowed_parents("sub", vec!["P".into()]).unwrap();
        assert!(!defs.is_applicable("sub", None));
        assert!(defs.is_applicable("sub", Some("P")));
        let mut m = CommandManager::new();
        assert!(m.start(&mut defs, "sub", &mut Host::default()).is_err());
        assert_eq!(last_error().0, 3);
        assert!(m.start(&mut defs, "nope", &mut Host::default()).is_err());
        assert_eq!(last_error().0, 4);
    }

    #[test]
    fn no_inputs_auto_executes() {
        let (mut defs, t) = setup(Trace {
            valid: true,
            auto: true,
            ..Trace::default()
        });
        let mut host = Host::default();
        let mut m = CommandManager::new();
        assert!(m.start(&mut defs, "cmd", &mut host).unwrap());
        assert_eq!(
            t.borrow().log,
            ["created", "validate", "execute", "destroy 1"]
        );
        assert_eq!(host.edits, ["a", "b"]);
        assert_eq!(host.steps, [("Cmd".to_owned(), 2)]);
        assert_eq!(m.active_command(), SELECT_COMMAND_ID);
        assert_eq!(m.last_repeatable(), Some("cmd"));
        assert_eq!(
            m.take_notices(),
            [
                CommandNotice::Starting("cmd".into()),
                CommandNotice::Created("cmd".into()),
                CommandNotice::Terminated("cmd".into(), TerminationReason::Completed)
            ]
        );
    }

    #[test]
    fn no_inputs_without_auto_execute_stays_active() {
        let (mut defs, t) = setup(Trace::default());
        let mut host = Host::default();
        let mut m = CommandManager::new();
        m.start(&mut defs, "cmd", &mut host).unwrap();
        assert_eq!(t.borrow().log, ["created", "activate"]);
        assert_eq!(m.active_command(), "cmd");
    }

    #[test]
    fn valid_result_preview_skips_execute() {
        let (mut defs, t) = setup(Trace {
            valid: true,
            valid_result: true,
            make_input: true,
            ..Trace::default()
        });
        let mut host = Host::default();
        let mut m = CommandManager::new();
        m.start(&mut defs, "cmd", &mut host).unwrap();
        assert_eq!(
            t.borrow().log,
            ["created", "validate", "preview", "activate"]
        );
        assert!(m.do_execute_preview(&mut host));
        assert_eq!(host.edits, ["preview"]);
        assert!(m.do_execute(true, &mut host).unwrap());
        assert_eq!(t.borrow().log[6..], ["deactivate", "validate", "destroy 1"]);
        assert_eq!(host.edits, ["preview"]);
        assert_eq!(host.steps, [("Cmd".to_owned(), 1)]);
        assert_eq!(m.active_command(), SELECT_COMMAND_ID);
    }

    #[test]
    fn invalid_inputs_never_execute() {
        let (mut defs, t) = setup(Trace {
            make_input: true,
            ..Trace::default()
        });
        let mut host = Host::default();
        let mut m = CommandManager::new();
        m.start(&mut defs, "cmd", &mut host).unwrap();
        assert_eq!(t.borrow().log, ["created", "validate", "activate"]);
        m.do_execute(false, &mut host).unwrap();
        assert_eq!(m.active_command(), "cmd");
        m.do_execute(true, &mut host).unwrap();
        assert_eq!(
            t.borrow().log[3..],
            ["validate", "deactivate", "validate", "destroy 1"]
        );
        assert!(host.edits.is_empty());
        assert!(host.steps.is_empty());
    }

    #[test]
    fn failed_execute_aborts_the_step() {
        let (mut defs, t) = setup(Trace {
            valid: true,
            fail: true,
            make_input: true,
            ..Trace::default()
        });
        let mut host = Host::default();
        let mut m = CommandManager::new();
        m.start(&mut defs, "cmd", &mut host).unwrap();
        m.do_execute(false, &mut host).unwrap();
        assert_eq!(m.active_command(), "cmd");
        assert!(host.edits.is_empty());
        m.do_execute(true, &mut host).unwrap();
        let log = t.borrow().log.clone();
        assert_eq!(log.last().unwrap(), "destroy 1");
        assert!(log.contains(&"execute".to_owned()));
        assert!(host.steps.is_empty());
    }

    #[test]
    fn changes_preview_and_cancel_rolls_back() {
        let (mut defs, t) = setup(Trace {
            valid: true,
            make_input: true,
            ..Trace::default()
        });
        let mut host = Host::default();
        let mut m = CommandManager::new();
        m.start(&mut defs, "cmd", &mut host).unwrap();
        let input = m.command().unwrap().inputs.item(0).unwrap();
        m.command_mut()
            .unwrap()
            .inputs
            .set_value(input, 2.0)
            .unwrap();
        m.input_changed(input, &mut host);
        assert_eq!(host.edits, ["preview"]);
        assert!(t.borrow().log.contains(&"changed".to_owned()));
        assert!(m.cancel(&mut host));
        assert!(host.edits.is_empty());
        assert_eq!(t.borrow().log.last().unwrap(), "destroy 2");
        assert!(!m.cancel(&mut host));
        // A cancelled command is not offered for repeat.
        assert_eq!(m.last_repeatable(), None);
    }

    #[test]
    fn step_execution_keeps_running_and_commits_each_step() {
        let (mut defs, _t) = setup(Trace {
            valid: true,
            make_input: true,
            ..Trace::default()
        });
        let mut host = Host::default();
        let mut m = CommandManager::new();
        m.start(&mut defs, "cmd", &mut host).unwrap();
        m.do_execute(false, &mut host).unwrap();
        assert_eq!(host.edits, ["a", "b"]);
        m.do_execute(false, &mut host).unwrap();
        assert_eq!(host.edits, ["a", "b", "a", "b"]);
        assert_eq!(host.steps.len(), 2);
        m.cancel(&mut host);
        assert_eq!(host.edits.len(), 4);
    }

    #[test]
    fn starting_hook_cancels_and_pre_emption_executes() {
        let (mut defs, t) = setup(Trace {
            valid: true,
            make_input: true,
            ..Trace::default()
        });
        defs.add_button_definition("other", "Other", "", "")
            .unwrap();
        // The other command stays running: it has no inputs and does not auto-execute.
        defs.set_behavior("other", Rc::new(RefCell::new(Trace::default())))
            .unwrap();
        let mut host = Host::default();
        let mut m = CommandManager::new();
        m.start(&mut defs, "cmd", &mut host).unwrap();
        m.start(&mut defs, "other", &mut host).unwrap();
        assert_eq!(t.borrow().log.last().unwrap(), "destroy 4");
        assert_eq!(host.edits, ["a", "b"]);
        assert_eq!(m.active_command(), "other");
        m.set_starting_hook(|id| id == "cmd");
        assert!(!m.start(&mut defs, "cmd", &mut host).unwrap());
        assert_eq!(m.active_command(), "other");
    }

    #[test]
    fn check_box_definition_toggles_when_run() {
        let mut defs: CommandDefinitions<Host> = CommandDefinitions::new();
        defs.add_check_box_definition("chk", "C", "", false)
            .unwrap();
        let mut m = CommandManager::new();
        m.start(&mut defs, "chk", &mut Host::default()).unwrap();
        assert_eq!(
            defs.get("chk").unwrap().control,
            ControlKind::CheckBox { is_checked: true }
        );
    }

    #[test]
    fn command_setters() {
        let mut c = Command::new("x", CommandInputs::default());
        assert!(c.set_dialog_initial_size(0, 5).is_err());
        assert!(c.set_dialog_minimum_size(5, 0).is_err());
        assert!(!c.set_dialog_size(5, 0).unwrap());
        assert!(c.set_dialog_size(5, -1).is_err());
        assert!(c.set_help_file("no-such-help.html").is_err());
        assert!(c.set_cursor("no-such.png", -2, -3).is_err());
        assert!(c.set_cursor("", -2, -3).unwrap());
        c.began = true;
        assert!(c.set_dialog_size(5, 5).unwrap());
        assert!(c.set_help_file("").is_err());
    }
}
