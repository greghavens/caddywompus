//! The TypeScript host checks and emits programs before running them as ES modules in V8.
//!
//! A separate compiler isolate runs per load. One runtime isolate is created on the main thread the first time a program loads and is shared by
//! every program; each program gets its own context (its own global object), so two programs
//! never see each other's globals. A program's entry file is its main module. Its static
//! imports are resolved before it runs. A local specifier names a file in the program
//! (missing files and import cycles are errors), and the built-in specifiers of
//! [`crate::typescript::builtin_module`] give generated modules that re-export the global
//! `cw` object or one namespace of it.
//!
//! The global `cw` object is built from the installed class table (see
//! [`crate::dispatch`]): every class of the seven namespaces becomes a JavaScript class whose
//! properties and methods forward to the dispatch layer, so argument checks and the
//! last-error check are the same as in every other language. API objects carry a native
//! handle; when the engine collects the object the handle is released. An event handler is
//! an instance of a handler class the program subclasses; the event side keeps only a weak
//! reference to the instance, so a handler the program drops stops receiving notifications.
//! `cw` also carries `terminate`, `autoTerminate`, `doEvents`, `log`, `btoa`, `atob`,
//! `scriptWorkingDirectory`, `parameters` and `result`; the global object carries the
//! strict `btoa`/`atob` and the `process` compatibility object.
//!
//! `run` evaluates the module graph (once per load), drains the microtask queue, then calls
//! the module's exported `run(context)` with the context object; `stop` calls the exported
//! `stop(context)`. An uncaught exception fails the call with a report naming the message
//! and the `(Ln <line>, Col <col>)` location; a thrown value that is not an `Error` reports
//! that no stack trace is available.

mod auth;
use auth::auth;
mod compiler;
mod crypto;
pub mod repl;
use crypto::crypto;
mod fetch;
mod files;
use fetch::fetch;
mod secrets;
mod socket;
use secrets::secret;
use socket::socket;
mod timers;
mod web;
use files::native_file;
pub use timers::next_timer_delay;
pub(crate) use timers::poll_timers;
use timers::{cancel, schedule};
use web::{decode, encode, url};

use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::path::{Component, Path, PathBuf};
use std::rc::Rc;
use std::sync::Once;

use crate::binding::BindingError;
use crate::dispatch::{ApiValue, ClassKind, Director, HandlerHandle, MemberKind, ObjRef, schema};
use crate::hosts::{
    ContextArgument, ModuleLoader, ProgramFailure, ProgramModule, ProgramRuntime, ProgramSpec,
};
use crate::typescript::{
    BtoaInput, BuiltinModule, JsArgument, PROCESS_NODE_VERSION, PROCESS_PLATFORM, PROCESS_TITLE,
    ScriptException, builtin_module, global_atob, global_btoa, namespace_atob, namespace_btoa,
};

macro_rules! web_prelude {
    ($tail:expr) => {
        concat!(
            "((...args)=>{(",
            include_str!("web.js"),
            ")(args[0]);(",
            include_str!("crypto.js"),
            ")(args[0]);(",
            include_str!("fetch.js"),
            ")(args[0]);(",
            include_str!("socket.js"),
            ")(args[0]);return (",
            $tail,
            ")(...args);})"
        )
    };
}
const PRELUDE: &str = web_prelude!(concat!(
    "((...args)=>{(",
    include_str!("worker.js"),
    ")(args[0]);return (",
    include_str!("prelude.js"),
    ")(...args);})"
));
const NAMESPACES: [&str; 7] = [
    "core", "fusion", "cam", "volume", "sim", "electron", "drawing",
];

/// Where the host writes `cw.log` lines and failures of event handlers.
pub type Report = Rc<dyn Fn(&str)>;

static PLATFORM: Once = Once::new();

thread_local! {
    /// The shared isolate of this thread (created on first use, never dropped).
    static ISOLATE: Cell<*mut v8::OwnedIsolate> = const { Cell::new(std::ptr::null_mut()) };
    /// The programs whose code is executing, innermost last.
    static ACTIVE: RefCell<Vec<Rc<ProgramState>>> = const { RefCell::new(Vec::new()) };
    /// Module identity hash to the file it was compiled from (or the built-in it is).
    static MODULE_KEYS: RefCell<HashMap<i32, ModuleKey>> = RefCell::new(HashMap::new());
    /// Where `cw.log` lines go.
    static REPORT: RefCell<Option<Report>> = const { RefCell::new(None) };
}

/// Sets where `cw.log` lines and handler failures are written.
pub fn set_report(report: Option<Report>) {
    REPORT.with(|slot| *slot.borrow_mut() = report);
}

fn report(text: &str) {
    let report = REPORT.with(|slot| slot.borrow().clone());
    if let Some(report) = report {
        report(text);
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
enum ModuleKey {
    File(PathBuf),
    Builtin(String),
}

/// The isolate of this thread.
///
/// The isolate is created once and lives for the rest of the thread. Code that runs inside
/// a program (a native function, an event delivery, `doEvents` running another program)
/// re-enters it through this pointer, the way the engine's own scopes do; every use opens
/// its own handle scope.
fn initialize_platform() {
    PLATFORM.call_once(|| {
        let platform = v8::new_default_platform(0, false).make_shared();
        v8::V8::initialize_platform(platform);
        v8::V8::initialize();
    });
}
fn isolate() -> &'static mut v8::OwnedIsolate {
    initialize_platform();
    ISOLATE.with(|slot| {
        if slot.get().is_null() {
            let mut isolate = v8::Isolate::new(v8::CreateParams::default());
            isolate.set_microtasks_policy(v8::MicrotasksPolicy::Explicit);
            slot.set(Box::into_raw(Box::new(isolate)));
        }
        // SAFETY: the pointer comes from `Box::into_raw` above and is never freed; the
        // isolate belongs to this thread (the slot is thread-local).
        unsafe { &mut *slot.get() }
    })
}

/// What the natives of one program reach.
#[derive(Default)]
struct ProgramState {
    prompt_log: RefCell<Option<Vec<String>>>,
    workers: worker::Workers,
    sockets: socket::Sockets,
    fetches: fetch::Fetches,
    auth: auth::Auth,
    secrets: secrets::Store,
    timers: timers::Timers,
    decoders: RefCell<HashMap<u32, encoding_rs::Decoder>>,
    files: files::Files,
    output: Rc<compiler::Output>,
    entry: PathBuf,
    runtime: RefCell<Option<Rc<ProgramRuntime>>>,
    parameters: RefCell<String>,
    result: RefCell<String>,
    hooks: RefCell<Option<Hooks>>,
}

struct Hooks {
    context: v8::Global<v8::Context>,
    wrap: v8::Global<v8::Function>,
    handle_of: v8::Global<v8::Function>,
    director_of: v8::Global<v8::Function>,
    notify: v8::Global<v8::Function>,
    handle_template: v8::Global<v8::ObjectTemplate>,
    namespace: Option<v8::Global<v8::Object>>,
}

fn active() -> Option<Rc<ProgramState>> {
    ACTIVE.with(|stack| stack.borrow().last().cloned())
}

fn with_active<R>(state: &Rc<ProgramState>, body: impl FnOnce() -> R) -> R {
    struct Pop;
    impl Drop for Pop {
        fn drop(&mut self) {
            ACTIVE.with(|stack| {
                stack.borrow_mut().pop();
            });
        }
    }
    ACTIVE.with(|stack| stack.borrow_mut().push(Rc::clone(state)));
    let _pop = Pop;
    body()
}

// ---------------------------------------------------------------------------------------
// Values across the boundary.

fn throw(scope: &mut v8::PinScope, error: &BindingError) {
    let message =
        v8::String::new(scope, error.message()).unwrap_or_else(|| v8::String::empty(scope));
    let exception = match error {
        BindingError::Type(_) | BindingError::Attribute(_) => {
            v8::Exception::type_error(scope, message)
        }
        BindingError::Index(_) => v8::Exception::range_error(scope, message),
        BindingError::Runtime(_) | BindingError::Import(_) => v8::Exception::error(scope, message),
    };
    scope.throw_exception(exception);
}

fn throw_script(scope: &mut v8::PinScope, error: &ScriptException) {
    let (exception, name) = match error {
        ScriptException::Type(message) => {
            let message =
                v8::String::new(scope, message).unwrap_or_else(|| v8::String::empty(scope));
            (v8::Exception::type_error(scope, message), None)
        }
        ScriptException::Runtime(..) => {
            let message = v8::String::new(scope, &error.to_string())
                .unwrap_or_else(|| v8::String::empty(scope));
            (v8::Exception::error(scope, message), None)
        }
        ScriptException::Named { name, message } => {
            let message =
                v8::String::new(scope, message).unwrap_or_else(|| v8::String::empty(scope));
            (v8::Exception::error(scope, message), Some(name.clone()))
        }
    };
    if let (Some(name), Ok(object)) = (name, v8::Local::<v8::Object>::try_from(exception)) {
        let key = v8::String::new(scope, "name").unwrap_or_else(|| v8::String::empty(scope));
        if let Some(value) = v8::String::new(scope, &name) {
            object.set(scope, key.into(), value.into());
        }
    }
    scope.throw_exception(exception);
}

fn hook<'s>(
    scope: &mut v8::PinScope<'s, '_>,
    pick: impl FnOnce(&Hooks) -> &v8::Global<v8::Function>,
) -> Option<v8::Local<'s, v8::Function>> {
    let state = active()?;
    let hooks = state.hooks.borrow();
    let hooks = hooks.as_ref()?;
    Some(v8::Local::new(scope, pick(hooks)))
}

/// The native handle of an API object: an object with one internal field holding the
/// boxed [`ObjRef`], released when the engine collects the handle.
fn make_handle<'s>(
    scope: &mut v8::PinScope<'s, '_>,
    object: ObjRef,
) -> Option<v8::Local<'s, v8::Object>> {
    let state = active()?;
    let template = {
        let hooks = state.hooks.borrow();
        v8::Local::new(scope, &hooks.as_ref()?.handle_template)
    };
    let handle = template.new_instance(scope)?;
    let boxed = Box::into_raw(Box::new(object));
    let external = v8::External::new(scope, boxed.cast());
    handle.set_internal_field(0, external.into());
    let weak = v8::Weak::with_finalizer(
        scope,
        handle,
        Box::new(move |_| {
            // SAFETY: `boxed` came from `Box::into_raw` and the finalizer runs once.
            drop(unsafe { Box::from_raw(boxed) });
        }),
    );
    // The weak handle owns the finalizer; it must stay alive until the object is collected.
    std::mem::forget(weak);
    Some(handle)
}

fn object_of(scope: &mut v8::PinScope, handle: v8::Local<v8::Value>) -> Option<ObjRef> {
    let handle = v8::Local::<v8::Object>::try_from(handle).ok()?;
    if handle.internal_field_count() != 1 {
        return None;
    }
    let field = handle.get_internal_field(scope, 0)?;
    let external = v8::Local::<v8::External>::try_from(field).ok()?;
    let pointer = external.value().cast::<ObjRef>();
    // SAFETY: handles are made only by `make_handle`, whose box lives until the handle is
    // collected; the handle is alive here.
    Some(unsafe { &*pointer }.clone())
}

fn to_js<'s>(scope: &mut v8::PinScope<'s, '_>, value: ApiValue) -> v8::Local<'s, v8::Value> {
    match value {
        ApiValue::None | ApiValue::Handler(_) | ApiValue::Foreign(_) => v8::null(scope).into(),
        ApiValue::Bool(flag) => v8::Boolean::new(scope, flag).into(),
        #[allow(clippy::cast_precision_loss)]
        ApiValue::Int(number) => v8::Number::new(scope, number as f64).into(),
        ApiValue::Float(number) => v8::Number::new(scope, number).into(),
        ApiValue::Str(text) => v8::String::new(scope, &text)
            .map_or_else(|| v8::String::empty(scope).into(), Into::into),
        ApiValue::Object(object) => {
            let object_type = object.object_type();
            let (Some(handle), Some(wrap)) = (make_handle(scope, object), hook(scope, |h| &h.wrap))
            else {
                return v8::null(scope).into();
            };
            let object_type = v8::String::new(scope, &object_type)
                .map_or_else(|| v8::String::empty(scope).into(), Into::into);
            let receiver = v8::undefined(scope).into();
            wrap.call(scope, receiver, &[handle.into(), object_type])
                .unwrap_or_else(|| v8::null(scope).into())
        }
        ApiValue::List(items) | ApiValue::Vector(crate::dispatch::VectorValue { items, .. }) => {
            let elements: Vec<v8::Local<v8::Value>> =
                items.into_iter().map(|item| to_js(scope, item)).collect();
            v8::Array::new_with_elements(scope, &elements).into()
        }
    }
}

fn from_js(scope: &mut v8::PinScope, value: v8::Local<v8::Value>) -> ApiValue {
    if value.is_null_or_undefined() {
        return ApiValue::None;
    }
    if value.is_boolean() {
        return ApiValue::Bool(value.is_true());
    }
    if value.is_number() {
        let number = value.number_value(scope).unwrap_or(f64::NAN);
        #[allow(clippy::cast_possible_truncation)]
        if number.fract() == 0.0 && number.abs() < 9.007_199_254_740_992e15 {
            return ApiValue::Int(number as i64);
        }
        return ApiValue::Float(number);
    }
    if value.is_string() {
        return ApiValue::Str(value.to_rust_string_lossy(scope));
    }
    if let Ok(array) = v8::Local::<v8::Array>::try_from(value) {
        let mut items = Vec::new();
        for index in 0..array.length() {
            let item = array
                .get_index(scope, index)
                .unwrap_or_else(|| v8::undefined(scope).into());
            items.push(from_js(scope, item));
        }
        return ApiValue::List(items);
    }
    let receiver = v8::undefined(scope).into();
    if let Some(handle_of) = hook(scope, |h| &h.handle_of)
        && let Some(handle) = handle_of.call(scope, receiver, &[value])
        && let Some(object) = object_of(scope, handle)
    {
        return ApiValue::Object(object);
    }
    if let Some(director_of) = hook(scope, |h| &h.director_of)
        && let Some(director) = director_of.call(scope, receiver, &[value])
        && let Ok(director) = v8::Local::<v8::Object>::try_from(director)
        && director.internal_field_count() == 1
        && let Some(field) = director.get_internal_field(scope, 0)
        && let Ok(external) = v8::Local::<v8::External>::try_from(field)
    {
        let pointer = external.value().cast::<Rc<Director>>();
        // SAFETY: director handles are made only by `native_director`, whose box lives
        // until the handle (owned by the handler instance) is collected.
        let director = unsafe { &*pointer }.clone();
        return ApiValue::Handler(HandlerHandle(director));
    }
    ApiValue::Str(value.to_rust_string_lossy(scope))
}

fn args_from(scope: &mut v8::PinScope, list: v8::Local<v8::Value>) -> Vec<ApiValue> {
    match v8::Local::<v8::Array>::try_from(list) {
        Ok(array) => (0..array.length())
            .map(|index| {
                let item = array
                    .get_index(scope, index)
                    .unwrap_or_else(|| v8::undefined(scope).into());
                from_js(scope, item)
            })
            .collect(),
        Err(_) => Vec::new(),
    }
}

// ---------------------------------------------------------------------------------------
// Natives.

fn native_schema(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let namespace = args.get(0).to_rust_string_lossy(scope);
    let Some(schema) = schema() else {
        throw(
            scope,
            &BindingError::Runtime("the API class table is not installed".to_owned()),
        );
        return;
    };
    let mut classes = Vec::new();
    for class in schema.namespace(&namespace) {
        let mut members = Vec::new();
        for member in &class.members {
            let (kind, settable) = match &member.kind {
                MemberKind::Property { set, .. } => ("property", set.is_some()),
                MemberKind::Method { .. } => ("method", false),
                MemberKind::Static { .. } => ("static", false),
            };
            members
                .push(serde_json::json!({"name": member.name, "kind": kind, "settable": settable}));
        }
        let mut desc = serde_json::json!({
            "name": class.name(),
            "classType": class.class_type,
            "base": class.base,
            "collection": schema.is_collection(class.class_type),
            "members": members,
        });
        match &class.kind {
            ClassKind::Object => desc["kind"] = "object".into(),
            ClassKind::Enum(values) => {
                desc["kind"] = "enum".into();
                desc["values"] = serde_json::json!(values);
            }
            ClassKind::Handler { args } => {
                desc["kind"] = "handler".into();
                desc["args"] = (*args).into();
            }
        }
        classes.push(desc);
    }
    let text = serde_json::Value::Array(classes).to_string();
    if let Some(text) = v8::String::new(scope, &text) {
        rv.set(text.into());
    }
}

fn finish_call(
    scope: &mut v8::PinScope,
    result: Result<ApiValue, BindingError>,
    rv: &mut v8::ReturnValue<v8::Value>,
) {
    match result {
        Ok(value) => {
            let value = to_js(scope, value);
            rv.set(value);
        }
        Err(error) => throw(scope, &error),
    }
}

fn native_get(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let (Some(schema), Some(object)) = (schema(), object_of(scope, args.get(0))) else {
        throw(scope, &BindingError::Type("not an API object".to_owned()));
        return;
    };
    let name = args.get(1).to_rust_string_lossy(scope);
    let result = cw_features::error::outside_member_calls(|| schema.get(&object, &name));
    finish_call(scope, result, &mut rv);
}

fn native_set(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    _rv: v8::ReturnValue<v8::Value>,
) {
    let (Some(schema), Some(object)) = (schema(), object_of(scope, args.get(0))) else {
        throw(scope, &BindingError::Type("not an API object".to_owned()));
        return;
    };
    let name = args.get(1).to_rust_string_lossy(scope);
    let value = from_js(scope, args.get(2));
    if let Err(error) =
        cw_features::error::outside_member_calls(|| schema.set(&object, &name, value))
    {
        throw(scope, &error);
    }
}

fn native_call(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let (Some(schema), Some(object)) = (schema(), object_of(scope, args.get(0))) else {
        throw(scope, &BindingError::Type("not an API object".to_owned()));
        return;
    };
    let name = args.get(1).to_rust_string_lossy(scope);
    let values = args_from(scope, args.get(2));
    let result = cw_features::error::outside_member_calls(|| schema.call(&object, &name, &values));
    finish_call(scope, result, &mut rv);
}

fn native_call_static(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let Some(schema) = schema() else {
        throw(
            scope,
            &BindingError::Runtime("the API class table is not installed".to_owned()),
        );
        return;
    };
    let class_type = args.get(0).to_rust_string_lossy(scope);
    let name = args.get(1).to_rust_string_lossy(scope);
    let values = args_from(scope, args.get(2));
    let result = cw_features::error::outside_member_calls(|| {
        schema.call_static(&class_type, &name, &values)
    });
    finish_call(scope, result, &mut rv);
}

fn native_same(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let same = match (object_of(scope, args.get(0)), object_of(scope, args.get(1))) {
        (Some(a), Some(b)) => a.same(&b),
        _ => false,
    };
    rv.set(v8::Boolean::new(scope, same).into());
}

/// `director(instance)`: the host side of a handler instance. The director holds the
/// instance weakly and calls its `notify` when an event fires; the returned handle object
/// owns the director and is stored on the instance, so the director lives as long as the
/// program keeps the instance.
fn native_director(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let Ok(instance) = v8::Local::<v8::Object>::try_from(args.get(0)) else {
        return;
    };
    let Some(state) = active() else {
        return;
    };
    let target = Rc::new(v8::Weak::new(scope, instance));
    let owner = Rc::downgrade(&state);
    let director = Rc::new(Director::new(move |event_args| {
        if let Some(owner) = owner.upgrade() {
            deliver(&owner, &target, event_args);
        }
    }));
    let Some(template) = state
        .hooks
        .borrow()
        .as_ref()
        .map(|hooks| v8::Local::new(scope, &hooks.handle_template))
    else {
        return;
    };
    let Some(handle) = template.new_instance(scope) else {
        return;
    };
    let boxed = Box::into_raw(Box::new(director));
    let external = v8::External::new(scope, boxed.cast());
    handle.set_internal_field(0, external.into());
    let weak = v8::Weak::with_finalizer(
        scope,
        handle,
        Box::new(move |_| {
            // SAFETY: `boxed` came from `Box::into_raw` and the finalizer runs once.
            drop(unsafe { Box::from_raw(boxed) });
        }),
    );
    std::mem::forget(weak);
    rv.set(handle.into());
}

/// Calls a handler instance's `notify` with the event arguments.
fn deliver(state: &Rc<ProgramState>, target: &Rc<v8::Weak<v8::Object>>, args: ApiValue) {
    with_active(state, || {
        cw_features::error::outside_member_calls(|| {
            let isolate = isolate();
            v8::scope!(let scope, isolate);
            let Some(instance) = target.to_local(scope) else {
                return;
            };
            let (context, notify) = {
                let hooks = state.hooks.borrow();
                let Some(hooks) = hooks.as_ref() else {
                    return;
                };
                (
                    v8::Local::new(scope, &hooks.context),
                    v8::Local::new(scope, &hooks.notify),
                )
            };
            let scope = &mut v8::ContextScope::new(scope, context);
            let try_catch = std::pin::pin!(v8::TryCatch::new(scope));
            let try_catch = &mut try_catch.init();
            let args = to_js(try_catch, args);
            let receiver = v8::undefined(try_catch).into();
            let called = notify.call(try_catch, receiver, &[instance.into(), args]);
            if called.is_none() {
                report(&describe_exception(try_catch, Some(&state.output)));
            }
            try_catch.perform_microtask_checkpoint();
        });
    });
}

fn runtime_of_active() -> Option<Rc<ProgramRuntime>> {
    active().and_then(|state| state.runtime.borrow().clone())
}

fn native_terminate(
    scope: &mut v8::PinScope,
    _args: v8::FunctionCallbackArguments,
    _rv: v8::ReturnValue<v8::Value>,
) {
    if let Some(runtime) = runtime_of_active() {
        crate::globals::terminate(&runtime);
        scope.terminate_execution();
    }
}

fn native_get_auto_terminate(
    scope: &mut v8::PinScope,
    _args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let flag = runtime_of_active().is_some_and(|runtime| runtime.auto_terminate());
    rv.set(v8::Boolean::new(scope, flag).into());
}

fn native_set_auto_terminate(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    _rv: v8::ReturnValue<v8::Value>,
) {
    let value = args.get(0);
    if !value.is_boolean() {
        throw_script(
            scope,
            &ScriptException::Type("cw.autoTerminate must be a boolean".to_owned()),
        );
        return;
    }
    if let Some(runtime) = runtime_of_active() {
        runtime.set_auto_terminate(value.is_true());
    }
}

fn native_do_events(
    scope: &mut v8::PinScope,
    _args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    if let Some(session) = crate::core_api::session() {
        session.do_events();
    }
    rv.set(v8::Boolean::new(scope, true).into());
}

fn native_log(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    _rv: v8::ReturnValue<v8::Value>,
) {
    let text = args.get(0).to_rust_string_lossy(scope);
    if let Some(state) = active()
        && let Some(lines) = state.prompt_log.borrow_mut().as_mut()
    {
        lines.push(text);
    } else {
        report(&text);
    }
}

fn native_btoa(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let data = args.get(0);
    let url_safe = args.get(1).boolean_value(scope);
    let text = if let Ok(bytes) = v8::Local::<v8::Uint8Array>::try_from(data) {
        let mut buffer = vec![0; bytes.byte_length()];
        bytes.copy_contents(&mut buffer);
        namespace_btoa(BtoaInput::Bytes(&buffer), url_safe)
    } else if data.is_string() {
        let text = data.to_rust_string_lossy(scope);
        namespace_btoa(BtoaInput::Text(&text), url_safe)
    } else {
        throw_script(
            scope,
            &ScriptException::Type("cw.btoa expects a string or a Uint8Array".to_owned()),
        );
        return;
    };
    if let Some(text) = v8::String::new(scope, &text) {
        rv.set(text.into());
    }
}

fn js_argument<'a>(
    scope: &mut v8::PinScope,
    value: v8::Local<v8::Value>,
    text: &'a mut String,
) -> JsArgument<'a> {
    if value.is_string() {
        *text = value.to_rust_string_lossy(scope);
        JsArgument::Str(text)
    } else if value.is_boolean() {
        JsArgument::Bool(value.is_true())
    } else {
        JsArgument::Other
    }
}

fn native_atob(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let (mut first, mut second) = (String::new(), String::new());
    let mut arguments = Vec::new();
    if args.length() > 0 {
        arguments.push(js_argument(scope, args.get(0), &mut first));
    }
    if args.length() > 1 {
        arguments.push(js_argument(scope, args.get(1), &mut second));
    }
    match namespace_atob(&arguments) {
        Ok(text) => {
            if let Some(text) = v8::String::new(scope, &text) {
                rv.set(text.into());
            }
        }
        Err(error) => throw_script(scope, &error),
    }
}

fn native_global_btoa(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let text = (args.length() > 0).then(|| args.get(0).to_rust_string_lossy(scope));
    match global_btoa(text.as_deref()) {
        Ok(text) => {
            if let Some(text) = v8::String::new(scope, &text) {
                rv.set(text.into());
            }
        }
        Err(error) => throw_script(scope, &error),
    }
}

fn native_global_atob(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let mut text = String::new();
    let argument = (args.length() > 0).then(|| js_argument(scope, args.get(0), &mut text));
    match global_atob(argument) {
        Ok(text) => {
            if let Some(text) = v8::String::new(scope, &text) {
                rv.set(text.into());
            }
        }
        Err(error) => throw_script(scope, &error),
    }
}

fn native_working_directory(
    scope: &mut v8::PinScope,
    _args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let folder = active()
        .and_then(|state| {
            state
                .entry
                .parent()
                .map(|folder| folder.to_string_lossy().into_owned())
        })
        .unwrap_or_default();
    if let Some(folder) = v8::String::new(scope, &folder) {
        rv.set(folder.into());
    }
}

fn native_get_parameters(
    scope: &mut v8::PinScope,
    _args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let text = active()
        .map(|state| state.parameters.borrow().clone())
        .unwrap_or_default();
    if let Some(text) = v8::String::new(scope, &text) {
        rv.set(text.into());
    }
}

fn native_get_result(
    scope: &mut v8::PinScope,
    _args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let text = active()
        .map(|state| state.result.borrow().clone())
        .unwrap_or_default();
    if let Some(text) = v8::String::new(scope, &text) {
        rv.set(text.into());
    }
}

fn native_set_result(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    _rv: v8::ReturnValue<v8::Value>,
) {
    let text = args.get(0).to_rust_string_lossy(scope);
    if let Some(state) = active() {
        *state.result.borrow_mut() = text;
    }
}

/// Puts each native function on the object under its name.
macro_rules! install_natives {
    ($scope:expr, $target:expr, $($name:literal => $function:ident),* $(,)?) => {
        $(
            let key = v8::String::new($scope, $name).ok_or("a native name")?;
            let function = v8::Function::new($scope, $function).ok_or("a native function")?;
            $target.set($scope, key.into(), function.into());
        )*
    };
}

// ---------------------------------------------------------------------------------------
// Errors.
mod worker;
use worker::worker;

/// The report of the exception a try-catch scope caught.
fn describe_exception<'s, 'o: 's, 'i: 'o>(
    scope: &mut v8::PinnedRef<'_, v8::TryCatch<'s, 'o, v8::HandleScope<'i>>>,
    output: Option<&compiler::Output>,
) -> String {
    let Some(exception) = scope.exception() else {
        return "the program was terminated".to_owned();
    };
    let is_error = exception.is_native_error();
    let text = exception.to_rust_string_lossy(scope);
    let location = scope.message().map(|message| {
        let line = message.get_line_number(scope).unwrap_or(0);
        // Native binding exceptions can lack a source column. The runtime
        // reports this as the unsigned representation of -1.
        let column = message.get_start_column().checked_add(1).unwrap_or(0);
        let resource = message
            .get_script_resource_name(scope)
            .map(|name| name.to_rust_string_lossy(scope))
            .unwrap_or_default();
        let (line, column) = output
            .and_then(|o| o.original(&resource, line, column))
            .unwrap_or((line, column));
        (resource, line, column)
    });
    let mut report = format!("Uncaught exception: {text}");
    if let Some((resource, line, column)) = location {
        report.push_str(&format!(" (Ln {line}, Col {column})"));
        if !resource.is_empty() {
            report.push_str(&format!(" in {resource}"));
        }
    }
    if !is_error {
        report.push_str("\nThe thrown value is not an Error, so no stack trace is available.");
    } else if let Some(stack) = scope.stack_trace()
        && let Ok(stack) = v8::Local::<v8::String>::try_from(stack)
    {
        let stack = stack.to_rust_string_lossy(scope);
        if !stack.is_empty() {
            report.push('\n');
            if let Some(o) = output {
                report.push_str(&o.stack(&stack));
            } else {
                report.push_str(&stack);
            }
        }
    }
    report
}

// ---------------------------------------------------------------------------------------
// Modules.

fn normalize(path: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for component in path.components() {
        match component {
            Component::ParentDir => {
                out.pop();
            }
            Component::CurDir => {}
            other => out.push(other.as_os_str()),
        }
    }
    out
}

/// Compiles the module graph of `entry` depth first, refusing cycles.
fn compile_graph<'s>(
    scope: &mut v8::PinScope<'s, '_>,
    entry: &Path,
    compiled: &mut HashMap<PathBuf, v8::Global<v8::Module>>,
    visiting: &mut Vec<PathBuf>,
    output: &compiler::Output,
) -> Result<v8::Local<'s, v8::Module>, String> {
    if let Some(module) = compiled.get(entry) {
        return Ok(v8::Local::new(scope, module));
    }
    if visiting.contains(&entry.to_path_buf()) {
        return Err(format!(
            "the module '{}' imports itself through a cycle",
            entry.display()
        ));
    }
    let text = output
        .sources
        .get(entry)
        .ok_or_else(|| format!("no emitted code for {}", entry.display()))?;
    let name = entry.to_string_lossy().into_owned();
    let resource = v8::String::new(scope, &name).ok_or("the module name is too long")?;
    let source_text = v8::String::new(scope, text).ok_or("the module is too large")?;
    let origin = v8::ScriptOrigin::new(
        scope,
        resource.into(),
        0,
        0,
        false,
        0,
        None,
        false,
        false,
        true,
        None,
    );
    let mut source = v8::script_compiler::Source::new(source_text, Some(&origin));
    let module = {
        let try_catch = std::pin::pin!(v8::TryCatch::new(scope));
        let try_catch = &mut try_catch.init();
        match v8::script_compiler::compile_module(try_catch, &mut source) {
            Some(module) => v8::Global::new(try_catch, module),
            None => return Err(describe_exception(try_catch, Some(output))),
        }
    };
    let module = v8::Local::new(scope, &module);
    MODULE_KEYS.with(|keys| {
        keys.borrow_mut().insert(
            module.get_identity_hash().get(),
            ModuleKey::File(entry.to_path_buf()),
        );
    });
    visiting.push(entry.to_path_buf());
    let requests = module.get_module_requests();
    for index in 0..requests.length() {
        let Some(request) = requests.get(scope, index) else {
            continue;
        };
        let Ok(request) = v8::Local::<v8::ModuleRequest>::try_from(request) else {
            continue;
        };
        let specifier = request.get_specifier().to_rust_string_lossy(scope);
        if builtin_module(&specifier).is_some() {
            continue;
        }
        let path = output
            .links
            .get(entry)
            .and_then(|m| m.get(&specifier))
            .ok_or_else(|| format!("unresolved import '{specifier}'"))?;
        compile_graph(scope, path, compiled, visiting, output)?;
    }
    visiting.pop();
    compiled.insert(entry.to_path_buf(), v8::Global::new(scope, module));
    Ok(module)
}

thread_local! {
    static LINKS:RefCell<Option<Rc<compiler::Output>>>=const{RefCell::new(None)};
    /// The compiled modules of the program being instantiated.
    static INSTANTIATING: RefCell<HashMap<PathBuf, v8::Global<v8::Module>>> = RefCell::new(HashMap::new());
}

fn resolve_module<'s>(
    context: v8::Local<'s, v8::Context>,
    specifier: v8::Local<'s, v8::String>,
    _attributes: v8::Local<'s, v8::FixedArray>,
    referrer: v8::Local<'s, v8::Module>,
) -> Option<v8::Local<'s, v8::Module>> {
    v8::callback_scope!(unsafe scope, context);
    let specifier = specifier.to_rust_string_lossy(scope);
    if let Some(builtin) = builtin_module(&specifier) {
        return builtin_module_for(scope, &specifier, &builtin);
    }
    let referrer = MODULE_KEYS.with(|keys| {
        keys.borrow()
            .get(&referrer.get_identity_hash().get())
            .cloned()
    });
    let Some(ModuleKey::File(referrer)) = referrer else {
        return None;
    };
    let path = LINKS.with(|links| {
        links
            .borrow()
            .as_ref()?
            .links
            .get(&referrer)?
            .get(&specifier)
            .cloned()
    })?;
    INSTANTIATING.with(|modules| {
        modules
            .borrow()
            .get(&path)
            .map(|module| v8::Local::new(scope, module))
    })
}

/// The generated module of a built-in specifier: its exports are the members of the global
/// `cw` object (or of one namespace) plus a `default` export of the same object; `fs` and
/// `fs/promises` export the file functions of the `cw` object's file layer.
fn builtin_module_for<'s>(
    scope: &mut v8::PinScope<'s, '_>,
    specifier: &str,
    builtin: &BuiltinModule,
) -> Option<v8::Local<'s, v8::Module>> {
    let target = builtin_target(scope, builtin)?;
    let names = target.get_own_property_names(scope, v8::GetPropertyNamesArgs::default())?;
    let mut export_names = vec![v8::String::new(scope, "default")?];
    if matches!(
        builtin,
        BuiltinModule::Api {
            namespace: None,
            ..
        }
    ) {
        export_names.push(v8::String::new(scope, "cw")?);
    }
    for index in 0..names.length() {
        let name = names.get_index(scope, index)?;
        export_names.push(name.to_string(scope)?);
    }
    let module_name = v8::String::new(scope, specifier)?;
    let module = v8::Module::create_synthetic_module(
        scope,
        module_name,
        &export_names,
        builtin_evaluation_steps,
    );
    MODULE_KEYS.with(|keys| {
        keys.borrow_mut().insert(
            module.get_identity_hash().get(),
            ModuleKey::Builtin(specifier.to_owned()),
        );
    });
    Some(module)
}

fn builtin_target<'s>(
    scope: &mut v8::PinScope<'s, '_>,
    builtin: &BuiltinModule,
) -> Option<v8::Local<'s, v8::Object>> {
    let context = scope.get_current_context();
    let global = context.global(scope);
    let cw_key = v8::String::new(scope, "cw")?;
    let cw = global.get(scope, cw_key.into())?.to_object(scope)?;
    match builtin {
        BuiltinModule::Api {
            namespace: None, ..
        } => Some(cw),
        BuiltinModule::Api {
            namespace: Some(namespace),
            ..
        } => {
            let key = v8::String::new(scope, namespace)?;
            cw.get(scope, key.into())?.to_object(scope)
        }
        BuiltinModule::Fs | BuiltinModule::FsPromises => {
            let key = v8::String::new(
                scope,
                if matches!(builtin, BuiltinModule::Fs) {
                    "fs"
                } else {
                    "fsPromises"
                },
            )?;
            let value = cw.get(scope, key.into())?;
            if value.is_object() {
                value.to_object(scope)
            } else {
                Some(v8::Object::new(scope))
            }
        }
    }
}

fn builtin_evaluation_steps<'s>(
    context: v8::Local<'s, v8::Context>,
    module: v8::Local<v8::Module>,
) -> Option<v8::Local<'s, v8::Value>> {
    v8::callback_scope!(unsafe scope, context);
    let key = MODULE_KEYS.with(|keys| {
        keys.borrow()
            .get(&module.get_identity_hash().get())
            .cloned()
    });
    let Some(ModuleKey::Builtin(specifier)) = key else {
        return None;
    };
    let builtin = builtin_module(&specifier)?;
    let target = builtin_target(scope, &builtin)?;
    let default = v8::String::new(scope, "default")?;
    module.set_synthetic_module_export(scope, default, target.into())?;
    if matches!(
        builtin,
        BuiltinModule::Api {
            namespace: None,
            ..
        }
    ) {
        let cw = v8::String::new(scope, "cw")?;
        module.set_synthetic_module_export(scope, cw, target.into())?;
    }
    let names = target.get_own_property_names(scope, v8::GetPropertyNamesArgs::default())?;
    for index in 0..names.length() {
        let name = names.get_index(scope, index)?.to_string(scope)?;
        let value = target.get(scope, name.into())?;
        module.set_synthetic_module_export(scope, name, value)?;
    }
    let resolver = v8::PromiseResolver::new(scope)?;
    let undefined = v8::undefined(scope).into();
    resolver.resolve(scope, undefined)?;
    Some(resolver.get_promise(scope).into())
}

// ---------------------------------------------------------------------------------------
// Programs.

/// Loads JavaScript programs.
#[derive(Clone, Copy, Debug, Default)]
pub struct JavaScriptLoader;

impl ModuleLoader for JavaScriptLoader {
    fn load(&self, program: &ProgramSpec) -> Option<Box<dyn ProgramModule>> {
        let entry = normalize(program.entry.path());
        Some(Box::new(JavaScriptProgram {
            state: Rc::new(ProgramState {
                prompt_log: RefCell::default(),
                workers: worker::Workers::default(),
                sockets: socket::Sockets::default(),
                fetches: fetch::Fetches::default(),
                auth: auth::Auth::default(),
                secrets: secrets::Store::new(&entry),
                timers: timers::Timers::default(),
                decoders: RefCell::default(),
                files: files::Files::new(entry.parent().unwrap_or(Path::new("."))),
                output: Rc::new(compiler::compile(&entry)),
                entry,
                runtime: RefCell::new(None),
                parameters: RefCell::new("{}".to_owned()),
                result: RefCell::new("{}".to_owned()),
                hooks: RefCell::new(None),
            }),
        }))
    }
}

/// One loaded JavaScript program.
struct JavaScriptProgram {
    state: Rc<ProgramState>,
}

impl Drop for JavaScriptProgram {
    fn drop(&mut self) {
        // An idle batch can still hold the context when another callback stops it.
        self.state.timers.clear();
        self.state.auth.cancel();
        self.state.hooks.borrow_mut().take();
    }
}

impl JavaScriptProgram {
    /// Creates the context, builds the globals and evaluates the module graph (once).
    fn ensure_loaded(&self) -> Result<(), String> {
        if self
            .state
            .hooks
            .borrow()
            .as_ref()
            .is_some_and(|hooks| hooks.namespace.is_some())
        {
            return Ok(());
        }
        let isolate = isolate();
        v8::scope!(let scope, isolate);
        let context = v8::Context::new(scope, v8::ContextOptions::default());
        let scope = &mut v8::ContextScope::new(scope, context);
        let try_catch = std::pin::pin!(v8::TryCatch::new(scope));
        let scope = &mut try_catch.init();

        let native = v8::Object::new(scope);
        install_natives!(scope, native,
            "schedule"=>schedule, "cancel"=>cancel,
            "encode"=>encode, "decode"=>decode, "url"=>url,
            "file" => native_file,
            "secret" => secret,
            "auth" => auth,
            "crypto" => crypto,
            "fetch" => fetch,
            "socket" => socket,
            "worker" => worker,
            "schema" => native_schema,
            "get" => native_get,
            "set" => native_set,
            "call" => native_call,
            "callStatic" => native_call_static,
            "same" => native_same,
            "director" => native_director,
            "terminate" => native_terminate,
            "getAutoTerminate" => native_get_auto_terminate,
            "setAutoTerminate" => native_set_auto_terminate,
            "doEvents" => native_do_events,
            "log" => native_log,
            "btoa" => native_btoa,
            "atob" => native_atob,
            "globalBtoa" => native_global_btoa,
            "globalAtob" => native_global_atob,
            "scriptWorkingDirectory" => native_working_directory,
            "getParameters" => native_get_parameters,
            "getResult" => native_get_result,
            "setResult" => native_set_result,
        );
        let namespaces: Vec<v8::Local<v8::Value>> = NAMESPACES
            .iter()
            .filter_map(|name| v8::String::new(scope, name).map(Into::into))
            .collect();
        let namespaces = v8::Array::new_with_elements(scope, &namespaces);
        let process = v8::Object::new(scope);
        for (key, value) in [
            ("title", PROCESS_TITLE),
            ("platform", PROCESS_PLATFORM),
            ("node", PROCESS_NODE_VERSION),
        ] {
            let key = v8::String::new(scope, key).ok_or("a process key")?;
            let value = v8::String::new(scope, value).ok_or("a process value")?;
            process.set(scope, key.into(), value.into());
        }
        let prelude_source = v8::String::new(scope, PRELUDE).ok_or("the prelude")?;
        let prelude = v8::Script::compile(scope, prelude_source, None)
            .and_then(|script| script.run(scope))
            .and_then(|value| v8::Local::<v8::Function>::try_from(value).ok());
        let Some(prelude) = prelude else {
            return Err(describe_exception(scope, Some(&self.state.output)));
        };
        let handle_template = v8::ObjectTemplate::new(scope);
        handle_template.set_internal_field_count(1);
        // The hooks must exist while the prelude runs (it calls no natives that need them,
        // but `wrap` is used by the first member calls of the program).
        let receiver = v8::undefined(scope).into();
        let hooks = with_active(&self.state, || {
            prelude.call(
                scope,
                receiver,
                &[native.into(), namespaces.into(), process.into()],
            )
        });
        let Some(hooks) = hooks.and_then(|value| value.to_object(scope)) else {
            return Err(describe_exception(scope, Some(&self.state.output)));
        };
        let function =
            |scope: &mut v8::PinScope<'_, '_>, name: &str| -> Option<v8::Global<v8::Function>> {
                let key = v8::String::new(scope, name)?;
                let value = hooks.get(scope, key.into())?;
                let function = v8::Local::<v8::Function>::try_from(value).ok()?;
                Some(v8::Global::new(scope, function))
            };
        let (Some(wrap), Some(handle_of), Some(director_of), Some(notify)) = (
            function(scope, "wrap"),
            function(scope, "handleOf"),
            function(scope, "directorOf"),
            function(scope, "notify"),
        ) else {
            return Err("the prelude did not return its hooks".to_owned());
        };
        *self.state.hooks.borrow_mut() = Some(Hooks {
            context: v8::Global::new(scope, context),
            wrap,
            handle_of,
            director_of,
            notify,
            handle_template: v8::Global::new(scope, handle_template),
            namespace: None,
        });

        let mut compiled = HashMap::new();
        let module = compile_graph(
            scope,
            &self.state.entry,
            &mut compiled,
            &mut Vec::new(),
            &self.state.output,
        )?;
        LINKS.with(|links| *links.borrow_mut() = Some(self.state.output.clone()));
        INSTANTIATING.with(|modules| *modules.borrow_mut() = compiled);
        let instantiated = module.instantiate_module(scope, resolve_module);
        INSTANTIATING.with(|modules| modules.borrow_mut().clear());
        LINKS.with(|links| links.borrow_mut().take());
        if instantiated != Some(true) {
            return Err(if scope.has_caught() {
                describe_exception(scope, Some(&self.state.output))
            } else {
                format!(
                    "the modules of {} could not be linked",
                    self.state.entry.display()
                )
            });
        }
        let evaluated = with_active(&self.state, || {
            let result = module.evaluate(scope);
            scope.perform_microtask_checkpoint();
            result
        });
        let Some(promise) = evaluated else {
            return Err(describe_exception(scope, Some(&self.state.output)));
        };
        if let Ok(promise) = v8::Local::<v8::Promise>::try_from(promise) {
            timers::settle(scope, &self.state, promise)?;
            if promise.state() == v8::PromiseState::Rejected {
                let reason = promise.result(scope);
                scope.throw_exception(reason);
                return Err(describe_exception(scope, Some(&self.state.output)));
            }
        }
        let namespace = module
            .get_module_namespace()
            .to_object(scope)
            .ok_or("the module has no namespace")?;
        if let Some(hooks) = self.state.hooks.borrow_mut().as_mut() {
            hooks.namespace = Some(v8::Global::new(scope, namespace));
        }
        Ok(())
    }

    /// Calls the exported `run` or `stop`; `Ok(false)` when it is not exported.
    fn call_entry(&self, function: &str, context: &ContextArgument) -> Result<bool, String> {
        self.ensure_loaded()?;
        let isolate = isolate();
        v8::scope!(let scope, isolate);
        let (context_handle, namespace) = {
            let hooks = self.state.hooks.borrow();
            let hooks = hooks.as_ref().ok_or("the program is not loaded")?;
            (
                v8::Local::new(scope, &hooks.context),
                v8::Local::new(
                    scope,
                    hooks
                        .namespace
                        .as_ref()
                        .ok_or("the program is not loaded")?,
                ),
            )
        };
        let scope = &mut v8::ContextScope::new(scope, context_handle);
        let try_catch = std::pin::pin!(v8::TryCatch::new(scope));
        let scope = &mut try_catch.init();
        let key = v8::String::new(scope, function).ok_or("an entry name")?;
        let Some(entry) = namespace
            .get(scope, key.into())
            .and_then(|value| v8::Local::<v8::Function>::try_from(value).ok())
        else {
            return Ok(false);
        };
        let text = match context {
            ContextArgument::Object(object) => {
                serde_json::Value::Object(object.clone()).to_string()
            }
            ContextArgument::Text(text) => text.clone(),
        };
        let text = v8::String::new(scope, &text).ok_or("the context")?;
        let argument = v8::json::parse(scope, text).ok_or("the context is not JSON")?;
        let receiver = v8::undefined(scope).into();
        let called = with_active(&self.state, || {
            let result = entry.call(scope, receiver, &[argument]);
            scope.perform_microtask_checkpoint();
            result
        });
        if let Some(value) = called
            && let Ok(promise) = v8::Local::<v8::Promise>::try_from(value)
            && promise.state() == v8::PromiseState::Rejected
        {
            let reason = promise.result(scope);
            scope.throw_exception(reason);
            return Err(describe_exception(scope, Some(&self.state.output)));
        }
        if called.is_none() {
            if scope.has_terminated() {
                scope.cancel_terminate_execution();
                return Ok(true);
            }
            return Err(describe_exception(scope, Some(&self.state.output)));
        }
        Ok(true)
    }
}

impl ProgramModule for JavaScriptProgram {
    fn transpile_errors(&self) -> Vec<String> {
        self.state.output.errors.clone()
    }
    fn run(
        &mut self,
        context: &ContextArgument,
        runtime: &Rc<ProgramRuntime>,
    ) -> Result<bool, ProgramFailure> {
        *self.state.runtime.borrow_mut() = Some(Rc::clone(runtime));
        match cw_features::error::outside_member_calls(|| self.call_entry("run", context)) {
            Ok(true) => Ok(true),
            Ok(false) => Err(ProgramFailure::new(format!(
                "{}: the program exports no run function",
                self.state.entry.display()
            ))),
            Err(report) => Err(ProgramFailure::new(report)),
        }
    }

    fn has_stop(&self) -> bool {
        let Some(namespace) = self.state.hooks.borrow().as_ref().and_then(|hooks| {
            hooks
                .namespace
                .as_ref()
                .map(|namespace| (hooks.context.clone(), namespace.clone()))
        }) else {
            return false;
        };
        let isolate = isolate();
        v8::scope!(let scope, isolate);
        let context = v8::Local::new(scope, &namespace.0);
        let scope = &mut v8::ContextScope::new(scope, context);
        let namespace = v8::Local::new(scope, &namespace.1);
        let Some(key) = v8::String::new(scope, "stop") else {
            return false;
        };
        namespace
            .get(scope, key.into())
            .is_some_and(|value| value.is_function())
    }

    fn stop(
        &mut self,
        context: &ContextArgument,
        runtime: &Rc<ProgramRuntime>,
    ) -> Result<bool, ProgramFailure> {
        *self.state.runtime.borrow_mut() = Some(Rc::clone(runtime));
        let outcome = cw_features::error::outside_member_calls(|| self.call_entry("stop", context));
        self.state.timers.clear();
        self.state.auth.cancel();
        *self.state.hooks.borrow_mut() = None;
        match outcome {
            Ok(_) => Ok(true),
            Err(report) => Err(ProgramFailure::new(report)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn relative_specifiers_resolve_against_the_importing_file() {
        let dir = tempfile::tempdir().unwrap();
        let util = dir.path().join("util.js");
        std::fs::write(&util, "export const value=1;").unwrap();
        let main = dir.path().join("main.js");
        std::fs::write(
            &main,
            "import './util'; import './sub/../util.js'; import './missing'; import 'lodash';",
        )
        .unwrap();
        let output = compiler::compile(&main);
        let imports = &output.links[&main];
        assert_eq!(imports["./util"], util);
        assert_eq!(imports["./sub/../util.js"], util);
        assert!(!imports.contains_key("./missing"));
        assert!(!imports.contains_key("lodash"));
    }
}
