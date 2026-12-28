//! The core classes the host itself implements, in the language-neutral class table.
//!
//! These are the classes behind script management and the event model: `Base`, the event
//! family (`Event`, `EventArgs`, the custom and application events with their argument and
//! handler classes), `ObjectCollection`, `Scripts`, `Script`, `ScriptInput`,
//! `APIPreferences`, the scripting members of `Application` and `Preferences`, and the
//! enumerations those members use.
//!
//! Everything reaches the application through the [`HostSession`] installed on the main
//! thread: the shared script manager, the API preferences, the product version, and the
//! hooks the application provides (the log file, the text-command processor, the idle
//! turn that `doEvents` runs).

mod design;
mod geometry;
pub mod simulation;
pub type ActiveDocument =
    Rc<RefCell<Option<std::sync::Arc<std::sync::Mutex<cw_design::Document>>>>>;
use std::any::Any;
use std::cell::RefCell;
use std::fmt;
use std::rc::Rc;

use crate::api::{ApiPreferences, Script, Scripts, SharedManager};
use crate::binding::{BindingError, BindingResult};
use crate::create::{ScriptInput, add_new};
use crate::dispatch::{
    ApiObject, ApiValue, ClassDef, ClassKind, MemberDef, MemberKind, ObjRef, Param, ParamType,
    Schema, ToArgs,
};
use crate::enums::{LogLevel, OperatingSystem, ProgrammingLanguage, ScriptSourceLocation};
use crate::error::{AddinError, AddinResult, last_error};
use crate::events::{CustomEventArgs, Event};
use crate::manager::{ApplicationEventArgs, ScriptManager};
use crate::paths::EntryPath;

/// Writes one line to the application log file.
pub type LogSink = Rc<dyn Fn(&str, LogLevel)>;
/// Runs a text command and returns its output.
pub type TextCommandRunner = Rc<dyn Fn(&str) -> AddinResult<String>>;
/// Runs one idle turn of the application (`doEvents`).
pub type IdleTurn = Rc<dyn Fn()>;

/// What the API objects of the host reach in the running application.
#[derive(Clone)]
pub struct HostSession {
    /// The cage draft shared by form handles during an edit.
    form: Rc<RefCell<Option<design::sketch::forms::PendingForm>>>,
    /// The desktop lends its active document during a script call.
    pub document: ActiveDocument,
    /// Manufacturing state loaned alongside the active design during a host call.
    /// Local studies borrowed with the active document.
    pub simulation: Rc<RefCell<simulation::Product>>,
    /// Design material resolution for study assignments.
    pub simulation_material: simulation::MaterialLookup,
    /// Shared manufacturing data.
    pub manufacturing: Rc<RefCell<cw_cam::document::Manufacturing>>,
    /// Whether the active document is in its manufacturing workspace.
    pub machining_workspace: Rc<std::cell::Cell<bool>>,
    /// The script manager.
    pub manager: SharedManager,
    /// The API preferences (`Preferences.apiPreferences`).
    pub api_preferences: Rc<RefCell<ApiPreferences>>,
    /// The product version (`Application.version`).
    pub version: String,
    /// The application log file (`Application.log` with the file log type).
    pub log_file: Option<LogSink>,
    /// The text-command processor (`Application.executeTextCommand`).
    pub text_commands: Option<TextCommandRunner>,
    /// The application's idle turn (`doEvents`); without one, the manager's own idle turn
    /// runs.
    pub idle_turn: Option<IdleTurn>,
}

impl fmt::Debug for HostSession {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("HostSession")
            .field("version", &self.version)
            .finish_non_exhaustive()
    }
}

impl HostSession {
    /// A session over a manager with default API preferences and no application hooks.
    #[must_use]
    pub fn new(manager: SharedManager, version: impl Into<String>) -> Self {
        let default_path = manager
            .borrow()
            .paths()
            .default_programs
            .to_string_lossy()
            .into_owned();
        Self {
            document: Rc::default(),
            form: Rc::default(),
            simulation: Rc::default(),
            simulation_material: |_| None,
            manufacturing: Rc::default(),
            machining_workspace: Rc::default(),
            manager,
            api_preferences: Rc::new(RefCell::new(ApiPreferences::new(default_path))),
            version: version.into(),
            log_file: None,
            text_commands: None,
            idle_turn: None,
        }
    }

    /// Runs one idle turn: the application's when it gave one, otherwise the manager's.
    pub fn do_events(&self) {
        match &self.idle_turn {
            Some(turn) => turn(),
            None => {
                ScriptManager::process_idle_shared(&self.manager);
            }
        }
    }
}

thread_local! {
    static SESSION: RefCell<Option<HostSession>> = const { RefCell::new(None) };
}

/// Installs the session the API objects of this thread use.
pub fn install_session(session: HostSession) {
    SESSION.with(|slot| *slot.borrow_mut() = Some(session));
}

/// Removes the session.
pub fn clear_session() {
    SESSION.with(|slot| *slot.borrow_mut() = None);
}

/// The installed session.
#[must_use]
pub fn session() -> Option<HostSession> {
    SESSION.with(|slot| slot.borrow().clone())
}

fn require_session() -> BindingResult<HostSession> {
    session().ok_or_else(|| {
        BindingError::Runtime(crate::error::runtime_error_text(
            2,
            "the application is not available",
        ))
    })
}

/// Turns a host member's result into a binding result: a failure stays recorded as the
/// last error (the call's final check raises it); the value is discarded.
fn host<T>(result: AddinResult<T>, ok: impl FnOnce(T) -> ApiValue) -> BindingResult<ApiValue> {
    Ok(match result {
        Ok(value) => ok(value),
        Err(_) => ApiValue::None,
    })
}

/// Records a failure as the last error, the way a host member does.
fn fail(error: AddinError) -> BindingResult<ApiValue> {
    let _ = crate::error::api(|| -> AddinResult<()> { Err(error) });
    Ok(ApiValue::None)
}

// ---------------------------------------------------------------------------------------
// Class types.

/// `cw::core::Base`.
pub const BASE: &str = "cw::core::Base";
/// `cw::core::Application`.
pub const APPLICATION: &str = "cw::core::Application";
/// `cw::core::Event`.
pub const EVENT: &str = "cw::core::Event";
/// `cw::core::EventArgs`.
pub const EVENT_ARGS: &str = "cw::core::EventArgs";
/// `cw::core::CustomEvent`.
pub const CUSTOM_EVENT: &str = "cw::core::CustomEvent";
/// `cw::core::CustomEventArgs`.
pub const CUSTOM_EVENT_ARGS: &str = "cw::core::CustomEventArgs";
/// `cw::core::CustomEventHandler`.
pub const CUSTOM_EVENT_HANDLER: &str = "cw::core::CustomEventHandler";
/// `cw::core::ApplicationEvent`.
pub const APPLICATION_EVENT: &str = "cw::core::ApplicationEvent";
/// `cw::core::ApplicationEventArgs`.
pub const APPLICATION_EVENT_ARGS: &str = "cw::core::ApplicationEventArgs";
/// `cw::core::ApplicationEventHandler`.
pub const APPLICATION_EVENT_HANDLER: &str = "cw::core::ApplicationEventHandler";
/// `cw::core::ObjectCollection`.
pub const OBJECT_COLLECTION: &str = "cw::core::ObjectCollection";
/// `cw::core::Scripts`.
pub const SCRIPTS: &str = "cw::core::Scripts";
/// `cw::core::Script`.
pub const SCRIPT: &str = "cw::core::Script";
/// `cw::core::ScriptInput`.
pub const SCRIPT_INPUT: &str = "cw::core::ScriptInput";
/// `cw::core::APIPreferences`.
pub const API_PREFERENCES: &str = "cw::core::APIPreferences";
/// `cw::core::Preferences`.
pub const PREFERENCES: &str = "cw::core::Preferences";

// ---------------------------------------------------------------------------------------
// Objects.

/// The application singleton.
#[derive(Debug)]
pub struct ApplicationObject;

impl ApiObject for ApplicationObject {
    fn object_type(&self) -> String {
        APPLICATION.to_owned()
    }

    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().is::<Self>()
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// The application object.
#[must_use]
pub fn application() -> ObjRef {
    ObjRef::new(ApplicationObject)
}

/// `Preferences` (the scripting part).
#[derive(Debug)]
pub struct PreferencesObject;

impl ApiObject for PreferencesObject {
    fn object_type(&self) -> String {
        PREFERENCES.to_owned()
    }

    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().is::<Self>()
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// `APIPreferences`.
#[derive(Debug)]
pub struct ApiPreferencesObject;

impl ApiObject for ApiPreferencesObject {
    fn object_type(&self) -> String {
        API_PREFERENCES.to_owned()
    }

    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().is::<Self>()
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// A custom event object.
#[derive(Debug)]
pub struct CustomEventObject {
    event_id: String,
    event: Event<CustomEventArgs>,
}

impl ApiObject for CustomEventObject {
    fn object_type(&self) -> String {
        CUSTOM_EVENT.to_owned()
    }

    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|other| self.event.same_event(&other.event))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// The arguments of one custom-event delivery.
#[derive(Debug)]
pub struct CustomEventArgsObject {
    args: CustomEventArgs,
    firing: Option<ObjRef>,
}

impl ApiObject for CustomEventArgsObject {
    fn object_type(&self) -> String {
        CUSTOM_EVENT_ARGS.to_owned()
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl ToArgs for CustomEventArgs {
    fn to_args(&self) -> ApiValue {
        // The firing event is the live event registered under the id at delivery time.
        let firing = session().and_then(|session| {
            let events = session.manager.borrow().custom_events_shared();
            events.live_event(&self.event_id).map(|event| {
                ObjRef::new(CustomEventObject {
                    event_id: self.event_id.clone(),
                    event,
                })
            })
        });
        ApiValue::Object(ObjRef::new(CustomEventArgsObject {
            args: self.clone(),
            firing,
        }))
    }
}

/// An application event (`startupCompleted`).
#[derive(Debug)]
pub struct ApplicationEventObject {
    event: Event<ApplicationEventArgs>,
}

impl ApiObject for ApplicationEventObject {
    fn object_type(&self) -> String {
        APPLICATION_EVENT.to_owned()
    }

    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|other| self.event.same_event(&other.event))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// The arguments of an application event.
#[derive(Debug)]
pub struct ApplicationEventArgsObject {
    event_name: String,
}

impl ApiObject for ApplicationEventArgsObject {
    fn object_type(&self) -> String {
        APPLICATION_EVENT_ARGS.to_owned()
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl ToArgs for ApplicationEventArgs {
    fn to_args(&self) -> ApiValue {
        ApiValue::Object(ObjRef::new(ApplicationEventArgsObject {
            event_name: self.event_name.clone(),
        }))
    }
}

/// `ObjectCollection`.
#[derive(Debug)]
pub struct ObjectCollectionObject {
    items: RefCell<Vec<ObjRef>>,
    read_only: bool,
}

impl ObjectCollectionObject {
    /// A writable collection.
    #[must_use]
    pub fn new(items: Vec<ObjRef>) -> Self {
        Self {
            items: RefCell::new(items),
            read_only: false,
        }
    }

    /// A collection the program may read but not change.
    #[must_use]
    pub fn read_only(items: Vec<ObjRef>) -> Self {
        Self {
            items: RefCell::new(items),
            read_only: true,
        }
    }

    /// The items.
    #[must_use]
    pub fn items(&self) -> Vec<ObjRef> {
        self.items.borrow().clone()
    }
}

impl ApiObject for ObjectCollectionObject {
    fn object_type(&self) -> String {
        OBJECT_COLLECTION.to_owned()
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// `Scripts`.
#[derive(Debug)]
pub struct ScriptsObject(Scripts);

impl ApiObject for ScriptsObject {
    fn object_type(&self) -> String {
        SCRIPTS.to_owned()
    }

    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|other| Rc::ptr_eq(self.0.manager(), other.0.manager()))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// `Script`.
#[derive(Debug)]
pub struct ScriptObject(Script);

impl ApiObject for ScriptObject {
    fn object_type(&self) -> String {
        SCRIPT.to_owned()
    }

    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|other| self.0 == other.0)
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// `ScriptInput`.
#[derive(Debug)]
pub struct ScriptInputObject(RefCell<ScriptInput>);

impl ApiObject for ScriptInputObject {
    fn object_type(&self) -> String {
        SCRIPT_INPUT.to_owned()
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

// ---------------------------------------------------------------------------------------
// Member helpers.

fn downcast<'a, T: 'static>(object: &'a ObjRef, class: &str) -> BindingResult<&'a T> {
    object.downcast::<T>().ok_or_else(|| {
        BindingError::Type(format!(
            "the object is a {}, not a {class}",
            object.object_type()
        ))
    })
}

fn prop(name: &'static str, ty: &'static str, get: crate::dispatch::Getter) -> MemberDef {
    MemberDef {
        name,
        kind: MemberKind::Property { ty, get, set: None },
        reads_last_error: false,
    }
}

fn prop_rw(
    name: &'static str,
    ty: &'static str,
    get: crate::dispatch::Getter,
    set_ty: ParamType,
    set: crate::dispatch::Setter,
) -> MemberDef {
    MemberDef {
        name,
        kind: MemberKind::Property {
            ty,
            get,
            set: Some((set_ty, set)),
        },
        reads_last_error: false,
    }
}

fn method(
    name: &'static str,
    params: Vec<Param>,
    returns: &'static str,
    call: crate::dispatch::MethodFn,
) -> MemberDef {
    MemberDef {
        name,
        kind: MemberKind::Method {
            params,
            returns,
            call,
        },
        reads_last_error: false,
    }
}

fn static_fn(
    name: &'static str,
    params: Vec<Param>,
    returns: &'static str,
    call: crate::dispatch::StaticFn,
) -> MemberDef {
    MemberDef {
        name,
        kind: MemberKind::Static {
            params,
            returns,
            call,
        },
        reads_last_error: false,
    }
}

fn object(class_type: &'static str) -> ParamType {
    ParamType::Object {
        class_type,
        nullable: false,
    }
}

fn class(
    class_type: &'static str,
    base: Option<&'static str>,
    members: Vec<MemberDef>,
) -> ClassDef {
    ClassDef {
        class_type,
        base,
        kind: ClassKind::Object,
        members,
    }
}

fn int_value(value: i32) -> ApiValue {
    ApiValue::Int(i64::from(value))
}

fn to_i32(value: &ApiValue) -> i32 {
    i32::try_from(value.as_int()).unwrap_or(if value.as_int() < 0 {
        i32::MIN
    } else {
        i32::MAX
    })
}

fn script_value(script: Script) -> ApiValue {
    ApiValue::Object(ObjRef::new(ScriptObject(script)))
}

fn script_of(object: &ObjRef) -> BindingResult<&Script> {
    Ok(&downcast::<ScriptObject>(object, "Script")?.0)
}

fn input_of(object: &ObjRef) -> BindingResult<&RefCell<ScriptInput>> {
    Ok(&downcast::<ScriptInputObject>(object, "ScriptInput")?.0)
}

fn collection_of(object: &ObjRef) -> BindingResult<&ObjectCollectionObject> {
    downcast::<ObjectCollectionObject>(object, "ObjectCollection")
}

fn handler_of(value: &ApiValue) -> Option<crate::dispatch::HandlerRef> {
    match value {
        ApiValue::Handler(handle) => Some(Rc::clone(&handle.0)),
        _ => None,
    }
}

fn index_of(value: &ApiValue) -> Option<usize> {
    usize::try_from(value.as_int()).ok()
}

// ---------------------------------------------------------------------------------------
// The class table.

/// The enumeration classes of the host, with their values.
#[must_use]
pub fn enum_classes() -> Vec<ClassDef> {
    let enumeration = |class_type, values: Vec<(&'static str, i64)>| ClassDef {
        class_type,
        base: None,
        kind: ClassKind::Enum(values),
        members: Vec::new(),
    };
    vec![
        enumeration(
            "cw::core::ProgrammingLanguages",
            vec![
                (
                    "PromptForLanguage",
                    i64::from(ProgrammingLanguage::PromptForLanguage.value()),
                ),
                (
                    "PythonProgrammingLanguage",
                    i64::from(ProgrammingLanguage::Python.value()),
                ),
                (
                    "CPPProgramminglanguage",
                    i64::from(ProgrammingLanguage::Cpp.value()),
                ),
                (
                    "TypeScriptProgrammingLanguage",
                    i64::from(ProgrammingLanguage::TypeScript.value()),
                ),
            ],
        ),
        enumeration(
            "cw::core::OperatingSystems",
            vec![
                (
                    "WindowsOperatingSystem",
                    i64::from(OperatingSystem::Windows.value()),
                ),
                (
                    "MacOperatingSystem",
                    i64::from(OperatingSystem::Mac.value()),
                ),
                (
                    "WindowsAndMacOperatingSystem",
                    i64::from(OperatingSystem::WindowsAndMac.value()),
                ),
            ],
        ),
        enumeration(
            "cw::core::ScriptSourceLocations",
            vec![
                (
                    "AppStoreScriptSourceLocation",
                    i64::from(ScriptSourceLocation::AppStore.value()),
                ),
                (
                    "OtherInstalledScriptSourceLocation",
                    i64::from(ScriptSourceLocation::OtherInstalled.value()),
                ),
                (
                    "UserDefinedScriptSourceLocation",
                    i64::from(ScriptSourceLocation::UserDefined.value()),
                ),
                (
                    "InternalScriptSourceLocation",
                    i64::from(ScriptSourceLocation::Internal.value()),
                ),
                (
                    "SamplesScriptSourceLocation",
                    i64::from(ScriptSourceLocation::Samples.value()),
                ),
                (
                    "LinkedScriptSourceLocation",
                    i64::from(ScriptSourceLocation::Linked.value()),
                ),
            ],
        ),
        enumeration(
            "cw::core::LogLevels",
            vec![
                ("ErrorLogLevel", LogLevel::Error as i64),
                ("WarningLogLevel", LogLevel::Warning as i64),
                ("InfoLogLevel", LogLevel::Info as i64),
            ],
        ),
        enumeration(
            "cw::core::LogTypes",
            vec![
                ("FileLogType", crate::enums::LogType::File as i64),
                ("ConsoleLogType", crate::enums::LogType::Console as i64),
            ],
        ),
    ]
}

fn base_class() -> ClassDef {
    class(
        BASE,
        None,
        vec![
            prop("objectType", "str", |object| {
                Ok(ApiValue::Str(object.object_type()))
            }),
            prop("isValid", "bool", |object| {
                let live = object.object().is_valid();
                // Stale handles report false even when the lookup recorded a design error.
                if !live {
                    cw_features::error::clear_last_error();
                }
                Ok(ApiValue::Bool(live))
            }),
        ],
    )
}

fn event_classes() -> Vec<ClassDef> {
    vec![
        class(
            EVENT,
            Some(BASE),
            vec![
                prop("name", "str", |object| {
                    if let Some(event) = object.downcast::<CustomEventObject>() {
                        return Ok(ApiValue::Str(event.event.name()));
                    }
                    if let Some(event) = object.downcast::<ApplicationEventObject>() {
                        return Ok(ApiValue::Str(event.event.name()));
                    }
                    Ok(ApiValue::Str(String::new()))
                }),
                prop("sender", "cw.core.Base", |_| {
                    Ok(ApiValue::Object(application()))
                }),
            ],
        ),
        class(
            EVENT_ARGS,
            Some(BASE),
            vec![prop("firingEvent", "cw.core.Event", |object| {
                if let Some(args) = object.downcast::<CustomEventArgsObject>() {
                    return Ok(ApiValue::object(args.firing.clone()));
                }
                if let Some(args) = object.downcast::<ApplicationEventArgsObject>() {
                    let event = session().and_then(|session| {
                        let manager = session.manager.borrow();
                        let event = manager.startup_completed();
                        (event.name() == args.event_name).then(|| {
                            ObjRef::new(ApplicationEventObject {
                                event: event.clone(),
                            })
                        })
                    });
                    return Ok(ApiValue::object(event));
                }
                Ok(ApiValue::None)
            })],
        ),
        class(
            CUSTOM_EVENT,
            Some(EVENT),
            vec![
                method(
                    "add",
                    vec![Param::new(
                        "handler",
                        ParamType::Handler(CUSTOM_EVENT_HANDLER),
                    )],
                    "bool",
                    |object, args| {
                        let event = downcast::<CustomEventObject>(object, "CustomEvent")?;
                        let Some(handler) = handler_of(&args[0]) else {
                            return Ok(ApiValue::Bool(false));
                        };
                        let handler: Rc<dyn crate::events::EventHandler<CustomEventArgs>> = handler;
                        Ok(ApiValue::Bool(event.event.add(&handler)))
                    },
                ),
                method(
                    "remove",
                    vec![Param::new(
                        "handler",
                        ParamType::Handler(CUSTOM_EVENT_HANDLER),
                    )],
                    "bool",
                    |object, args| {
                        let event = downcast::<CustomEventObject>(object, "CustomEvent")?;
                        let Some(handler) = handler_of(&args[0]) else {
                            return Ok(ApiValue::Bool(false));
                        };
                        let handler: Rc<dyn crate::events::EventHandler<CustomEventArgs>> = handler;
                        Ok(ApiValue::Bool(event.event.remove(&handler)))
                    },
                ),
                prop("eventId", "str", |object| {
                    let event = downcast::<CustomEventObject>(object, "CustomEvent")?;
                    Ok(ApiValue::Str(event.event_id.clone()))
                }),
            ],
        ),
        class(
            CUSTOM_EVENT_ARGS,
            Some(EVENT_ARGS),
            vec![prop("additionalInfo", "str", |object| {
                let args = downcast::<CustomEventArgsObject>(object, "CustomEventArgs")?;
                Ok(ApiValue::Str(args.args.additional_info.clone()))
            })],
        ),
        ClassDef {
            class_type: CUSTOM_EVENT_HANDLER,
            base: None,
            kind: ClassKind::Handler {
                args: CUSTOM_EVENT_ARGS,
            },
            members: Vec::new(),
        },
        class(
            APPLICATION_EVENT,
            Some(EVENT),
            vec![
                method(
                    "add",
                    vec![Param::new(
                        "handler",
                        ParamType::Handler(APPLICATION_EVENT_HANDLER),
                    )],
                    "bool",
                    |object, args| {
                        let event = downcast::<ApplicationEventObject>(object, "ApplicationEvent")?;
                        let Some(handler) = handler_of(&args[0]) else {
                            return Ok(ApiValue::Bool(false));
                        };
                        let handler: Rc<dyn crate::events::EventHandler<ApplicationEventArgs>> =
                            handler;
                        Ok(ApiValue::Bool(event.event.add(&handler)))
                    },
                ),
                method(
                    "remove",
                    vec![Param::new(
                        "handler",
                        ParamType::Handler(APPLICATION_EVENT_HANDLER),
                    )],
                    "bool",
                    |object, args| {
                        let event = downcast::<ApplicationEventObject>(object, "ApplicationEvent")?;
                        let Some(handler) = handler_of(&args[0]) else {
                            return Ok(ApiValue::Bool(false));
                        };
                        let handler: Rc<dyn crate::events::EventHandler<ApplicationEventArgs>> =
                            handler;
                        Ok(ApiValue::Bool(event.event.remove(&handler)))
                    },
                ),
            ],
        ),
        class(APPLICATION_EVENT_ARGS, Some(EVENT_ARGS), Vec::new()),
        ClassDef {
            class_type: APPLICATION_EVENT_HANDLER,
            base: None,
            kind: ClassKind::Handler {
                args: APPLICATION_EVENT_ARGS,
            },
            members: Vec::new(),
        },
    ]
}

fn object_collection_class() -> ClassDef {
    class(
        OBJECT_COLLECTION,
        Some(BASE),
        vec![
            static_fn("create", vec![], "cw.core.ObjectCollection", |_| {
                Ok(ApiValue::Object(ObjRef::new(ObjectCollectionObject::new(
                    Vec::new(),
                ))))
            }),
            static_fn(
                "createWithArray",
                vec![Param::new("array", ParamType::ObjectList(BASE))],
                "cw.core.ObjectCollection",
                |args| {
                    let items = match &args[0] {
                        ApiValue::List(items) => items
                            .iter()
                            .filter_map(ApiValue::as_object)
                            .cloned()
                            .collect(),
                        _ => Vec::new(),
                    };
                    Ok(ApiValue::Object(ObjRef::new(ObjectCollectionObject::new(
                        items,
                    ))))
                },
            ),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                "cw.core.Base",
                |object, args| {
                    let collection = collection_of(object)?;
                    let item = index_of(&args[0])
                        .and_then(|index| collection.items.borrow().get(index).cloned());
                    Ok(ApiValue::object(item))
                },
            ),
            prop("count", "int", |object| {
                let collection = collection_of(object)?;
                Ok(ApiValue::Int(
                    i64::try_from(collection.items.borrow().len()).unwrap_or(i64::MAX),
                ))
            }),
            method(
                "add",
                vec![Param::new("item", object(BASE))],
                "bool",
                |object, args| {
                    let collection = collection_of(object)?;
                    if collection.read_only {
                        return Ok(ApiValue::Bool(false));
                    }
                    let Some(item) = args[0].as_object() else {
                        return Ok(ApiValue::Bool(false));
                    };
                    collection.items.borrow_mut().push(item.clone());
                    Ok(ApiValue::Bool(true))
                },
            ),
            method(
                "removeByItem",
                vec![Param::new("item", object(BASE))],
                "bool",
                |object, args| {
                    let collection = collection_of(object)?;
                    if collection.read_only {
                        return Ok(ApiValue::Bool(false));
                    }
                    let Some(item) = args[0].as_object() else {
                        return Ok(ApiValue::Bool(false));
                    };
                    let mut items = collection.items.borrow_mut();
                    match items.iter().position(|candidate| candidate.same(item)) {
                        Some(index) => {
                            items.remove(index);
                            Ok(ApiValue::Bool(true))
                        }
                        None => Ok(ApiValue::Bool(false)),
                    }
                },
            ),
            method(
                "removeByIndex",
                vec![Param::new("index", ParamType::Int)],
                "bool",
                |object, args| {
                    let collection = collection_of(object)?;
                    if collection.read_only {
                        return Ok(ApiValue::Bool(false));
                    }
                    let mut items = collection.items.borrow_mut();
                    match index_of(&args[0]).filter(|&index| index < items.len()) {
                        Some(index) => {
                            items.remove(index);
                            Ok(ApiValue::Bool(true))
                        }
                        None => Ok(ApiValue::Bool(false)),
                    }
                },
            ),
            method(
                "find",
                vec![
                    Param::new("item", object(BASE)),
                    Param::optional("startIndex", ParamType::Int, ApiValue::Int(0)),
                ],
                "int",
                |object, args| {
                    let collection = collection_of(object)?;
                    let items = collection.items.borrow();
                    let start = index_of(&args[1]).unwrap_or(0);
                    let found = args[0].as_object().and_then(|item| {
                        items
                            .iter()
                            .enumerate()
                            .skip(start)
                            .find(|(_, candidate)| candidate.same(item))
                            .map(|(index, _)| index)
                    });
                    Ok(ApiValue::Int(found.map_or(-1, |index| {
                        i64::try_from(index).unwrap_or(i64::MAX)
                    })))
                },
            ),
            method(
                "contains",
                vec![Param::new("item", object(BASE))],
                "bool",
                |object, args| {
                    let collection = collection_of(object)?;
                    let found = args[0].as_object().is_some_and(|item| {
                        collection
                            .items
                            .borrow()
                            .iter()
                            .any(|candidate| candidate.same(item))
                    });
                    Ok(ApiValue::Bool(found))
                },
            ),
            method("clear", vec![], "bool", |object, _| {
                let collection = collection_of(object)?;
                if collection.read_only {
                    return Ok(ApiValue::Bool(false));
                }
                collection.items.borrow_mut().clear();
                Ok(ApiValue::Bool(true))
            }),
            method("asArray", vec![], "list[cw.core.Base]", |object, _| {
                let collection = collection_of(object)?;
                Ok(ApiValue::object_vector("Base", collection.items()))
            }),
        ],
    )
}

fn scripts_class() -> ClassDef {
    class(
        SCRIPTS,
        Some(BASE),
        vec![
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                "cw.core.Script",
                |object, args| {
                    let scripts = &downcast::<ScriptsObject>(object, "Scripts")?.0;
                    match index_of(&args[0]) {
                        Some(index) => host(scripts.item(index), script_value),
                        None => fail(AddinError::bad_call(format!(
                            "there is no program at index {}",
                            args[0].as_int()
                        ))),
                    }
                },
            ),
            prop("count", "int", |object| {
                let scripts = &downcast::<ScriptsObject>(object, "Scripts")?.0;
                Ok(ApiValue::Int(
                    i64::try_from(scripts.count()).unwrap_or(i64::MAX),
                ))
            }),
            method(
                "addNew",
                vec![Param::new(
                    "input",
                    ParamType::Object {
                        class_type: SCRIPT_INPUT,
                        nullable: true,
                    },
                )],
                "cw.core.Script",
                |object, args| {
                    let scripts = &downcast::<ScriptsObject>(object, "Scripts")?.0;
                    let input = match args[0].as_object() {
                        Some(input) => Some(input_of(input)?.borrow().clone()),
                        None => None,
                    };
                    let port = session().map_or(crate::manager::DEFAULT_DEBUG_PORT, |s| {
                        s.api_preferences.borrow().debugging_port()
                    });
                    let manager = Rc::clone(scripts.manager());
                    let added = add_new(&mut manager.borrow_mut(), input.as_ref(), port);
                    host(added, |entry: EntryPath| {
                        script_value(Script::new(Rc::clone(&manager), entry))
                    })
                },
            ),
            method(
                "createScriptInput",
                vec![
                    Param::new("name", ParamType::Str),
                    Param::new("programmingLanguage", ParamType::Int),
                    Param::new("isAddIn", ParamType::Bool),
                ],
                "cw.core.ScriptInput",
                |object, args| {
                    let scripts = &downcast::<ScriptsObject>(object, "Scripts")?.0;
                    let created = ScriptInput::create(
                        &scripts.manager().borrow(),
                        Some(args[0].as_str()),
                        to_i32(&args[1]),
                        args[2].as_bool(),
                    );
                    host(created, |input| {
                        ApiValue::Object(ObjRef::new(ScriptInputObject(RefCell::new(input))))
                    })
                },
            ),
            method(
                "addExisting",
                vec![Param::new("scriptFolderPath", ParamType::Str)],
                "cw.core.Script",
                |object, args| {
                    let scripts = &downcast::<ScriptsObject>(object, "Scripts")?.0;
                    host(scripts.add_existing(Some(args[0].as_str())), script_value)
                },
            ),
            method(
                "itemsByName",
                vec![Param::new("name", ParamType::Str)],
                "list[cw.core.Script]",
                |object, args| {
                    let scripts = &downcast::<ScriptsObject>(object, "Scripts")?.0;
                    host(scripts.items_by_name(args[0].as_str()), |found| {
                        ApiValue::object_vector(
                            "Script",
                            found
                                .into_iter()
                                .map(|script| ObjRef::new(ScriptObject(script))),
                        )
                    })
                },
            ),
            method(
                "itemByPath",
                vec![Param::new("folderPath", ParamType::Str)],
                "cw.core.Script",
                |object, args| {
                    let scripts = &downcast::<ScriptsObject>(object, "Scripts")?.0;
                    host(scripts.item_by_path(Some(args[0].as_str())), |found| {
                        found.map_or(ApiValue::None, script_value)
                    })
                },
            ),
        ],
    )
}

macro_rules! script_get {
    ($name:literal, $ty:literal, $member:ident, $convert:expr) => {
        prop($name, $ty, |object| {
            let script = script_of(object)?;
            host(script.$member(), $convert)
        })
    };
}

fn script_class() -> ClassDef {
    class(
        SCRIPT,
        Some(BASE),
        vec![
            script_get!("name", "str", name, ApiValue::Str),
            script_get!("id", "str", id, ApiValue::Str),
            script_get!("folder", "str", folder, ApiValue::Str),
            script_get!("description", "str", description, ApiValue::Str),
            script_get!("author", "str", author, ApiValue::Str),
            script_get!("version", "str", version, ApiValue::Str),
            script_get!("isAddIn", "bool", is_add_in, ApiValue::Bool),
            prop_rw(
                "isRunOnStartup",
                "bool",
                |object| host(script_of(object)?.is_run_on_startup(), ApiValue::Bool),
                ParamType::Bool,
                |object, value| {
                    let _ = script_of(object)?.set_is_run_on_startup(value.as_bool());
                    Ok(())
                },
            ),
            script_get!("isRunning", "bool", is_running, ApiValue::Bool),
            method("stop", vec![], "bool", |object, _| {
                host(script_of(object)?.stop(), ApiValue::Bool)
            }),
            method(
                "run",
                vec![Param::optional(
                    "waitForFinish",
                    ParamType::Bool,
                    ApiValue::Bool(false),
                )],
                "bool",
                |object, args| host(script_of(object)?.run(args[0].as_bool()), ApiValue::Bool),
            ),
            prop_rw(
                "isVisible",
                "bool",
                |object| host(script_of(object)?.is_visible(), ApiValue::Bool),
                ParamType::Bool,
                |object, value| {
                    let _ = script_of(object)?.set_is_visible(value.as_bool());
                    Ok(())
                },
            ),
            method("edit", vec![], "bool", |object, _| {
                host(script_of(object)?.edit(), ApiValue::Bool)
            }),
            script_get!(
                "programmingLanguage",
                "cw.core.ProgrammingLanguages",
                programming_language,
                |language: ProgrammingLanguage| int_value(language.value())
            ),
            script_get!(
                "targetOperatingSystem",
                "cw.core.OperatingSystems",
                target_operating_system,
                |os: OperatingSystem| int_value(os.value())
            ),
            script_get!("isInternal", "bool", is_internal, ApiValue::Bool),
            script_get!("isEditable", "bool", is_editable, ApiValue::Bool),
            script_get!("manifestContent", "str", manifest_content, ApiValue::Str),
            prop_rw(
                "isFavorite",
                "bool",
                |object| host(script_of(object)?.is_favorite(), ApiValue::Bool),
                ParamType::Bool,
                |object, value| {
                    let _ = script_of(object)?.set_is_favorite(value.as_bool());
                    Ok(())
                },
            ),
            script_get!(
                "location",
                "cw.core.ScriptSourceLocations",
                location,
                |location: ScriptSourceLocation| int_value(location.value())
            ),
            method("unlink", vec![], "bool", |object, _| {
                host(script_of(object)?.unlink(), ApiValue::Bool)
            }),
            script_get!("iconFilename", "str", icon_filename, ApiValue::Str),
            script_get!("appStoreURL", "str", app_store_url, ApiValue::Str),
            script_get!("helpFilename", "str", help_filename, ApiValue::Str),
        ],
    )
}

fn script_input_class() -> ClassDef {
    fn text(value: &ApiValue) -> Option<&str> {
        match value {
            ApiValue::Str(text) => Some(text),
            _ => None,
        }
    }
    class(
        SCRIPT_INPUT,
        Some(BASE),
        vec![
            prop_rw(
                "isAddIn",
                "bool",
                |object| Ok(ApiValue::Bool(input_of(object)?.borrow().is_add_in())),
                ParamType::Bool,
                |object, value| {
                    input_of(object)?
                        .borrow_mut()
                        .set_is_add_in(value.as_bool());
                    Ok(())
                },
            ),
            prop_rw(
                "programmingLanguage",
                "cw.core.ProgrammingLanguages",
                |object| {
                    Ok(int_value(
                        input_of(object)?.borrow().programming_language().value(),
                    ))
                },
                ParamType::Int,
                |object, value| {
                    let _ = input_of(object)?
                        .borrow_mut()
                        .set_programming_language(to_i32(&value));
                    Ok(())
                },
            ),
            prop_rw(
                "name",
                "str",
                |object| Ok(ApiValue::Str(input_of(object)?.borrow().name().to_owned())),
                ParamType::Str,
                |object, value| {
                    let _ = input_of(object)?.borrow_mut().set_name(text(&value));
                    Ok(())
                },
            ),
            prop_rw(
                "description",
                "str",
                |object| {
                    Ok(ApiValue::Str(
                        input_of(object)?.borrow().description().to_owned(),
                    ))
                },
                ParamType::Str,
                |object, value| {
                    input_of(object)?.borrow_mut().set_description(text(&value));
                    Ok(())
                },
            ),
            prop_rw(
                "author",
                "str",
                |object| {
                    Ok(ApiValue::Str(
                        input_of(object)?.borrow().author().to_owned(),
                    ))
                },
                ParamType::Str,
                |object, value| {
                    let _ = input_of(object)?.borrow_mut().set_author(text(&value));
                    Ok(())
                },
            ),
            prop_rw(
                "version",
                "str",
                |object| {
                    Ok(ApiValue::Str(
                        input_of(object)?.borrow().version().to_owned(),
                    ))
                },
                ParamType::Str,
                |object, value| {
                    let _ = input_of(object)?.borrow_mut().set_version(text(&value));
                    Ok(())
                },
            ),
            prop_rw(
                "targetOperatingSystem",
                "cw.core.OperatingSystems",
                |object| {
                    let input = input_of(object)?;
                    let result = crate::error::api(|| input.borrow().target_operating_system());
                    host(result, |os| int_value(os.value()))
                },
                ParamType::Int,
                |object, value| {
                    let _ = input_of(object)?
                        .borrow_mut()
                        .set_target_operating_system(to_i32(&value));
                    Ok(())
                },
            ),
            prop_rw(
                "targetFolder",
                "str",
                |object| Ok(ApiValue::Str(input_of(object)?.borrow().target_folder())),
                ParamType::Str,
                |object, value| {
                    let _ = input_of(object)?
                        .borrow_mut()
                        .set_target_folder(text(&value));
                    Ok(())
                },
            ),
            prop_rw(
                "runOnStartup",
                "bool",
                |object| Ok(ApiValue::Bool(input_of(object)?.borrow().run_on_startup())),
                ParamType::Bool,
                |object, value| {
                    let _ = input_of(object)?
                        .borrow_mut()
                        .set_run_on_startup(value.as_bool());
                    Ok(())
                },
            ),
        ],
    )
}

fn preferences_classes() -> Vec<ClassDef> {
    vec![
        class(
            PREFERENCES,
            Some(BASE),
            vec![prop("apiPreferences", "cw.core.APIPreferences", |_| {
                Ok(ApiValue::Object(ObjRef::new(ApiPreferencesObject)))
            })],
        ),
        class(
            API_PREFERENCES,
            Some(BASE),
            vec![
                prop_rw(
                    "defaultScriptLanguage",
                    "cw.core.ProgrammingLanguages",
                    |_| {
                        let session = require_session()?;
                        let result = crate::error::api(|| {
                            session.api_preferences.borrow().default_script_language()
                        });
                        host(result, |language| int_value(language.value()))
                    },
                    ParamType::Int,
                    |_, value| {
                        let session = require_session()?;
                        let _ = session
                            .api_preferences
                            .borrow_mut()
                            .set_default_script_language(to_i32(&value));
                        Ok(())
                    },
                ),
                prop_rw(
                    "defaultAddInLanguage",
                    "cw.core.ProgrammingLanguages",
                    |_| {
                        let session = require_session()?;
                        let result = crate::error::api(|| {
                            session.api_preferences.borrow().default_add_in_language()
                        });
                        host(result, |language| int_value(language.value()))
                    },
                    ParamType::Int,
                    |_, value| {
                        let session = require_session()?;
                        let _ = session
                            .api_preferences
                            .borrow_mut()
                            .set_default_add_in_language(to_i32(&value));
                        Ok(())
                    },
                ),
                prop_rw(
                    "defaultPathForScriptsAndAddIns",
                    "str",
                    |_| {
                        let session = require_session()?;
                        let path = session
                            .api_preferences
                            .borrow()
                            .default_path_for_scripts_and_add_ins()
                            .to_owned();
                        Ok(ApiValue::Str(path))
                    },
                    ParamType::Str,
                    |_, value| {
                        let session = require_session()?;
                        let _ = session
                            .api_preferences
                            .borrow_mut()
                            .set_default_path_for_scripts_and_add_ins(
                                Some(value.as_str()),
                                &mut session.manager.borrow_mut(),
                            );
                        Ok(())
                    },
                ),
                prop_rw(
                    "debuggingPort",
                    "int",
                    |_| {
                        let session = require_session()?;
                        let port = session.api_preferences.borrow().debugging_port();
                        Ok(int_value(port))
                    },
                    ParamType::Int,
                    |_, value| {
                        let session = require_session()?;
                        let _ = session
                            .api_preferences
                            .borrow_mut()
                            .set_debugging_port(to_i32(&value), &mut session.manager.borrow_mut());
                        Ok(())
                    },
                ),
                prop_rw(
                    "isDeveloperToolsEnabled",
                    "bool",
                    |_| {
                        let session = require_session()?;
                        let enabled = session
                            .api_preferences
                            .borrow()
                            .is_developer_tools_enabled();
                        Ok(ApiValue::Bool(enabled))
                    },
                    ParamType::Bool,
                    |_, value| {
                        let session = require_session()?;
                        session
                            .api_preferences
                            .borrow_mut()
                            .set_is_developer_tools_enabled(value.as_bool());
                        Ok(())
                    },
                ),
            ],
        ),
    ]
}

fn application_class() -> ClassDef {
    class(
        APPLICATION,
        Some(BASE),
        vec![
            prop("activeProduct", "cw.core.Product", |_| {
                design::active(false)
            }),
            prop("activeDocument", "cw.core.Document", |_| {
                design::active(true)
            }),
            static_fn("get", vec![], "cw.core.Application", |_| {
                Ok(ApiValue::object(session().map(|_| application())))
            }),
            static_fn(
                "log",
                vec![
                    Param::new("message", ParamType::Str),
                    Param::optional(
                        "level",
                        ParamType::Int,
                        ApiValue::Int(LogLevel::Info as i64),
                    ),
                    Param::optional(
                        "type",
                        ParamType::Int,
                        ApiValue::Int(crate::enums::LogType::Console as i64),
                    ),
                ],
                "void",
                |args| {
                    let session = require_session()?;
                    let message = args[0].as_str();
                    let level = match args[1].as_int() {
                        0 => LogLevel::Error,
                        1 => LogLevel::Warning,
                        _ => LogLevel::Info,
                    };
                    if args[2].as_int() == crate::enums::LogType::File as i64 {
                        if let Some(sink) = &session.log_file {
                            sink(message, level);
                        }
                    } else {
                        session.manager.borrow().console().write(message);
                    }
                    Ok(ApiValue::None)
                },
            ),
            MemberDef {
                reads_last_error: true,
                ..method("getLastError", vec![], "list", |_, _| {
                    let (code, description) = last_error();
                    Ok(ApiValue::List(vec![
                        ApiValue::Int(i64::from(code)),
                        ApiValue::Str(description),
                    ]))
                })
            },
            prop("scripts", "cw.core.Scripts", |_| {
                let session = require_session()?;
                Ok(ApiValue::Object(ObjRef::new(ScriptsObject(Scripts::new(
                    session.manager,
                )))))
            }),
            prop("preferences", "cw.core.Preferences", |_| {
                Ok(ApiValue::Object(ObjRef::new(PreferencesObject)))
            }),
            prop("version", "str", |_| {
                Ok(ApiValue::Str(require_session()?.version))
            }),
            method(
                "executeTextCommand",
                vec![Param::new("command", ParamType::Str)],
                "str",
                |_, args| {
                    let session = require_session()?;
                    match &session.text_commands {
                        Some(run) => host(run(args[0].as_str()), ApiValue::Str),
                        None => fail(AddinError::bad_call(
                            "text commands are not available in this session",
                        )),
                    }
                },
            ),
            method(
                "registerCustomEvent",
                vec![Param::new("eventId", ParamType::Str)],
                "cw.core.CustomEvent",
                |_, args| {
                    let session = require_session()?;
                    let events = session.manager.borrow().custom_events_shared();
                    let id = args[0].as_str().to_owned();
                    host(events.register(&id), |event| {
                        ApiValue::Object(ObjRef::new(CustomEventObject {
                            event_id: id,
                            event,
                        }))
                    })
                },
            ),
            method(
                "fireCustomEvent",
                vec![
                    Param::new("eventId", ParamType::Str),
                    Param::optional(
                        "additionalInfo",
                        ParamType::Str,
                        ApiValue::Str(String::new()),
                    ),
                ],
                "bool",
                |_, args| {
                    let session = require_session()?;
                    let events = session.manager.borrow().custom_events_shared();
                    host(
                        events.fire(args[0].as_str(), args[1].as_str()),
                        ApiValue::Bool,
                    )
                },
            ),
            method(
                "unregisterCustomEvent",
                vec![Param::new("eventId", ParamType::Str)],
                "bool",
                |_, args| {
                    let session = require_session()?;
                    let events = session.manager.borrow().custom_events_shared();
                    host(events.unregister(args[0].as_str()), ApiValue::Bool)
                },
            ),
            prop("isStartupComplete", "bool", |_| {
                let session = require_session()?;
                let result = session.manager.borrow().is_startup_complete();
                host(result, ApiValue::Bool)
            }),
            prop("startupCompleted", "cw.core.ApplicationEvent", |_| {
                let session = require_session()?;
                let event = session.manager.borrow().startup_completed().clone();
                Ok(ApiValue::Object(ObjRef::new(ApplicationEventObject {
                    event,
                })))
            }),
        ],
    )
}

/// Every core class the host implements, bases first.
#[must_use]
pub fn core_classes() -> Vec<ClassDef> {
    let mut classes = vec![base_class()];
    classes.extend(event_classes());
    classes.push(object_collection_class());
    classes.push(scripts_class());
    classes.push(script_class());
    classes.push(script_input_class());
    classes.extend(preferences_classes());
    classes.extend(geometry::classes());
    classes.extend(design::classes());
    classes.extend(simulation::classes());
    classes.push(application_class());
    classes.extend(enum_classes());
    classes
}

/// The class table of the host's core classes.
#[must_use]
pub fn core_schema() -> Schema {
    let mut schema = Schema::new();
    for class in core_classes() {
        schema.add(class);
    }
    schema
}
