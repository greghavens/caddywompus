//! The native module `cw._core` the proxy modules forward to.
//!
//! It holds the handles of API objects, converts values between Python and the class table
//! ([`crate::dispatch`]), raises the binding's exceptions, owns the event-handler directors,
//! and implements the module-level functions the core module attaches to the `cw` package
//! (`terminate`, `autoTerminate`, `doEvents`) plus `eventDirectorCallNotify`.

use std::cell::RefCell;
use std::rc::Rc;

use pyo3::exceptions::{
    PyAttributeError, PyImportError, PyIndexError, PyRuntimeError, PyTypeError,
};
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyDict, PyFloat, PyInt, PyList, PyModule, PyString, PyTuple};

use crate::binding::BindingError;
use crate::dispatch::{
    self, ApiValue, ClassKind, Director, HandlerHandle, MemberKind, ObjRef, Schema, VectorValue,
};
use crate::hosts::ProgramRuntime;

/// The handle a proxy keeps in its `this` attribute.
#[pyclass(unsendable, module = "cw._core", name = "Handle")]
#[derive(Debug)]
pub struct Handle {
    pub(crate) object: ObjRef,
}

#[pymethods]
impl Handle {
    /// The runtime class type of the object.
    #[getter]
    fn object_type(&self) -> String {
        self.object.object_type()
    }

    fn __repr__(&self) -> String {
        format!("<cw handle {}>", self.object.object_type())
    }
}

/// The director a handler instance keeps in its `this` attribute: the event side holds it
/// weakly, so the handler leaves its events when the program drops the instance.
#[pyclass(unsendable, module = "cw._core", name = "Director")]
pub struct PyDirector {
    pub(crate) director: Option<Rc<Director>>,
}

impl std::fmt::Debug for PyDirector {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("PyDirector")
    }
}

/// Where the host writes captured output and handler failures.
pub type Report = Rc<dyn Fn(&str)>;

/// The proxy-building helper module.
static PROXY: std::sync::OnceLock<Py<PyModule>> = std::sync::OnceLock::new();

thread_local! {
    /// The runtimes of the programs whose code is running, innermost last.
    static RUNTIMES: RefCell<Vec<Rc<ProgramRuntime>>> = const { RefCell::new(Vec::new()) };
    /// Where captured output and handler failures are written.
    static REPORT: RefCell<Option<Report>> = const { RefCell::new(None) };
}

/// Runs `body` with `runtime` as the calling program's runtime.
pub fn with_runtime<R>(runtime: Rc<ProgramRuntime>, body: impl FnOnce() -> R) -> R {
    struct Pop;
    impl Drop for Pop {
        fn drop(&mut self) {
            RUNTIMES.with(|stack| stack.borrow_mut().pop());
        }
    }
    RUNTIMES.with(|stack| stack.borrow_mut().push(runtime));
    let _pop = Pop;
    body()
}

/// The calling program's runtime.
#[must_use]
pub fn current_runtime() -> Option<Rc<ProgramRuntime>> {
    RUNTIMES.with(|stack| stack.borrow().last().cloned())
}

/// Sets where handler failures and captured output are reported.
pub fn set_report(report: Option<Report>) {
    REPORT.with(|slot| *slot.borrow_mut() = report);
}

pub(crate) fn report(text: &str) {
    let report = REPORT.with(|slot| slot.borrow().clone());
    if let Some(report) = report {
        report(text);
    }
}

fn schema() -> PyResult<Rc<Schema>> {
    dispatch::schema().ok_or_else(|| PyRuntimeError::new_err("2 : the API is not available"))
}

fn proxy(py: Python<'_>) -> PyResult<Bound<'_, PyModule>> {
    PROXY
        .get()
        .map(|module| module.bind(py).clone())
        .ok_or_else(|| PyRuntimeError::new_err("the proxy helper is not loaded"))
}

/// The exception a binding error raises.
pub(crate) fn to_py_err(error: BindingError) -> PyErr {
    match error {
        BindingError::Runtime(text) => PyRuntimeError::new_err(text),
        BindingError::Type(text) => PyTypeError::new_err(text),
        BindingError::Index(text) => PyIndexError::new_err(text),
        BindingError::Attribute(text) => PyAttributeError::new_err(text),
        BindingError::Import(text) => PyImportError::new_err(text),
    }
}

/// Converts a Python value to an API value.
pub(crate) fn from_py(value: &Bound<'_, PyAny>) -> PyResult<ApiValue> {
    if value.is_none() {
        return Ok(ApiValue::None);
    }
    if value.is_exact_instance_of::<PyBool>() {
        return Ok(ApiValue::Bool(value.extract::<bool>()?));
    }
    if value.is_instance_of::<PyInt>() {
        return Ok(match value.extract::<i64>() {
            Ok(number) => ApiValue::Int(number),
            Err(_) => ApiValue::Foreign("int".to_owned()),
        });
    }
    if value.is_instance_of::<PyFloat>() {
        return Ok(ApiValue::Float(value.extract::<f64>()?));
    }
    if value.is_instance_of::<PyString>() {
        return Ok(ApiValue::Str(value.extract::<String>()?));
    }
    if value.is_instance_of::<PyList>() || value.is_instance_of::<PyTuple>() {
        let mut items = Vec::new();
        for item in value.try_iter()? {
            items.push(from_py(&item?)?);
        }
        return Ok(ApiValue::List(items));
    }
    if let Ok(this) = value.getattr("this") {
        if let Ok(handle) = this.cast::<Handle>() {
            return Ok(ApiValue::Object(handle.borrow().object.clone()));
        }
        if let Ok(director) = this.cast::<PyDirector>()
            && let Some(director) = director.borrow().director.clone()
        {
            return Ok(ApiValue::Handler(HandlerHandle(director)));
        }
    }
    Ok(ApiValue::Foreign(value.get_type().name()?.to_string()))
}

/// Converts an API value to a Python value.
pub(crate) fn to_py<'py>(py: Python<'py>, value: ApiValue) -> PyResult<Bound<'py, PyAny>> {
    Ok(match value {
        ApiValue::None | ApiValue::Handler(_) | ApiValue::Foreign(_) => py.None().into_bound(py),
        ApiValue::Bool(flag) => PyBool::new(py, flag).to_owned().into_any(),
        ApiValue::Int(number) => number.into_pyobject(py)?.into_any(),
        ApiValue::Float(number) => PyFloat::new(py, number).into_any(),
        ApiValue::Str(text) => PyString::new(py, &text).into_any(),
        ApiValue::Object(object) => {
            let handle = Bound::new(py, Handle { object })?;
            proxy(py)?.call_method1("_wrap", (handle,))?
        }
        ApiValue::List(items) => {
            let list = PyList::empty(py);
            for item in items {
                list.append(to_py(py, item)?)?;
            }
            list.into_any()
        }
        ApiValue::Vector(VectorValue { element, items }) => {
            let list = PyList::empty(py);
            for item in items {
                list.append(to_py(py, item)?)?;
            }
            proxy(py)?.call_method1("_vector", (element, list))?
        }
    })
}

fn object_of(value: &Bound<'_, PyAny>) -> PyResult<ObjRef> {
    let this = value.getattr("this")?;
    let handle = this.cast::<Handle>()?;
    Ok(handle.borrow().object.clone())
}

fn args_of(args: &Bound<'_, PyTuple>) -> PyResult<Vec<ApiValue>> {
    args.iter().map(|item| from_py(&item)).collect()
}

#[pyfunction]
fn _get<'py>(py: Python<'py>, this: &Bound<'py, PyAny>, name: &str) -> PyResult<Bound<'py, PyAny>> {
    let object = object_of(this)?;
    let value = schema()?.get(&object, name).map_err(to_py_err)?;
    to_py(py, value)
}

#[pyfunction]
fn _set(this: &Bound<'_, PyAny>, name: &str, value: &Bound<'_, PyAny>) -> PyResult<bool> {
    let object = object_of(this)?;
    schema()?
        .set(&object, name, from_py(value)?)
        .map_err(to_py_err)?;
    Ok(true)
}

#[pyfunction]
fn _call<'py>(
    py: Python<'py>,
    this: &Bound<'py, PyAny>,
    name: &str,
    args: &Bound<'py, PyTuple>,
) -> PyResult<Bound<'py, PyAny>> {
    let object = object_of(this)?;
    let args = args_of(args)?;
    let value = schema()?.call(&object, name, &args).map_err(to_py_err)?;
    to_py(py, value)
}

#[pyfunction]
fn _static<'py>(
    py: Python<'py>,
    class_type: &str,
    name: &str,
    args: &Bound<'py, PyTuple>,
) -> PyResult<Bound<'py, PyAny>> {
    let args = args_of(args)?;
    let value = schema()?
        .call_static(class_type, name, &args)
        .map_err(to_py_err)?;
    to_py(py, value)
}

#[pyfunction]
fn _eq(lhs: &Bound<'_, PyAny>, rhs: &Bound<'_, PyAny>) -> PyResult<bool> {
    Ok(object_of(lhs)?.same(&object_of(rhs)?))
}

#[pyfunction]
fn _ne(lhs: &Bound<'_, PyAny>, rhs: &Bound<'_, PyAny>) -> PyResult<bool> {
    Ok(!object_of(lhs)?.same(&object_of(rhs)?))
}

/// The class descriptions of one namespace, for the proxy builder.
#[pyfunction]
fn _schema<'py>(py: Python<'py>, namespace: &str) -> PyResult<Bound<'py, PyList>> {
    let schema = schema()?;
    let out = PyList::empty(py);
    for class in schema.namespace(namespace) {
        let desc = PyDict::new(py);
        desc.set_item("name", class.name())?;
        desc.set_item("class_type", class.class_type)?;
        desc.set_item("base", class.base)?;
        match &class.kind {
            ClassKind::Object => desc.set_item("kind", "object")?,
            ClassKind::Enum(values) => {
                desc.set_item("kind", "enum")?;
                desc.set_item("values", values.clone())?;
            }
            ClassKind::Handler { args } => {
                desc.set_item("kind", "handler")?;
                desc.set_item("args", *args)?;
            }
        }
        let collection = schema.is_collection(class.class_type);
        desc.set_item("collection", collection)?;
        let item_type = match schema.member(class.class_type, "item").map(|m| &m.kind) {
            Some(MemberKind::Method { returns, .. }) => *returns,
            _ => "",
        };
        desc.set_item("item_type", item_type)?;
        let members = PyList::empty(py);
        for member in &class.members {
            let entry = PyDict::new(py);
            entry.set_item("name", member.name)?;
            match &member.kind {
                MemberKind::Property { ty, set, .. } => {
                    entry.set_item("kind", "property")?;
                    entry.set_item("returns", *ty)?;
                    entry.set_item("settable", set.is_some())?;
                    entry.set_item(
                        "set_type",
                        set.as_ref()
                            .map_or_else(String::new, |(ty, _)| ty.annotation()),
                    )?;
                }
                MemberKind::Method {
                    params, returns, ..
                }
                | MemberKind::Static {
                    params, returns, ..
                } => {
                    let is_static = matches!(member.kind, MemberKind::Static { .. });
                    entry.set_item("kind", if is_static { "static" } else { "method" })?;
                    entry.set_item("returns", *returns)?;
                    let list = PyList::empty(py);
                    for param in params {
                        let default = match &param.default {
                            Some(value) => to_py(py, value.clone())?,
                            None => py.None().into_bound(py),
                        };
                        list.append((
                            param.name,
                            param.ty.annotation(),
                            param.default.is_some(),
                            default,
                        ))?;
                    }
                    entry.set_item("params", list)?;
                }
            }
            members.append(entry)?;
        }
        desc.set_item("members", members)?;
        out.append(desc)?;
    }
    Ok(out)
}

/// Makes the director of a handler instance. `instance` is `None` for the handler base class
/// itself (nothing to call back).
#[pyfunction]
fn _new_director(instance: &Bound<'_, PyAny>, _class_type: &str) -> PyResult<PyDirector> {
    let director = if instance.is_none() {
        Director::new(|_| {})
    } else {
        let weak: Py<PyAny> = instance
            .py()
            .import("weakref")?
            .getattr("ref")?
            .call1((instance,))?
            .unbind();
        let owner = current_runtime();
        Director::new(move |args| {
            let deliver = || {
                Python::attach(|py| {
                    let Ok(target) = weak.bind(py).call0() else {
                        return;
                    };
                    if target.is_none() {
                        return;
                    }
                    let delivered =
                        to_py(py, args).and_then(|args| target.call_method1("notify", (args,)));
                    if let Err(error) = delivered {
                        report(&format_exception(py, &error));
                    }
                    super::flush_output(py);
                })
            };
            cw_features::error::outside_member_calls(|| match &owner {
                Some(runtime) => with_runtime(Rc::clone(runtime), deliver),
                None => deliver(),
            });
        })
    };
    Ok(PyDirector {
        director: Some(Rc::new(director)),
    })
}

/// `__disown__`: the handler is handed to the event side; it then stays connected after the
/// program drops it.
#[pyfunction]
fn _disown(instance: &Bound<'_, PyAny>) -> PyResult<()> {
    let this = instance.getattr("this")?;
    let director = this.cast::<PyDirector>()?;
    if let Some(director) = director.borrow().director.clone() {
        DISOWNED.with(|list| {
            list.borrow_mut()
                .push((director, instance.clone().unbind()))
        });
    }
    Ok(())
}

thread_local! {
    static DISOWNED: RefCell<Vec<(Rc<Director>, Py<PyAny>)>> = const { RefCell::new(Vec::new()) };
}

/// The base `notify` of a handler class that a program did not override.
#[pyfunction]
fn _handler_notify(_instance: &Bound<'_, PyAny>, _args: &Bound<'_, PyAny>) -> PyResult<()> {
    Err(PyRuntimeError::new_err(
        "the handler does not implement notify",
    ))
}

/// The formatted traceback of an exception, as the host writes it.
pub(crate) fn format_exception(py: Python<'_>, error: &PyErr) -> String {
    let formatted = py
        .import("traceback")
        .and_then(|traceback| {
            traceback.call_method1(
                "format_exception",
                (error.get_type(py), error.value(py), error.traceback(py)),
            )
        })
        .and_then(|lines| lines.extract::<Vec<String>>());
    match formatted {
        Ok(lines) => lines.concat(),
        Err(_) => error.to_string(),
    }
}

#[pyfunction]
fn cw_terminate() {
    if let Some(runtime) = current_runtime() {
        crate::globals::terminate(&runtime);
    }
}

#[pyfunction]
#[pyo3(name = "get_cw_autoTerminate")]
fn get_cw_auto_terminate() -> bool {
    current_runtime().is_some_and(|runtime| runtime.auto_terminate())
}

#[pyfunction]
#[pyo3(name = "set_cw_autoTerminate")]
fn set_cw_auto_terminate(value: &Bound<'_, PyAny>) -> PyResult<()> {
    if !value.is_exact_instance_of::<PyBool>() {
        return Err(PyTypeError::new_err(format!(
            "argument 1 of set_cw_autoTerminate must be a bool, not {}",
            value.get_type().name()?
        )));
    }
    let flag = value.extract::<bool>()?;
    if let Some(runtime) = current_runtime() {
        runtime.set_auto_terminate(flag);
    }
    Ok(())
}

#[pyfunction]
#[pyo3(name = "cw_doEvents")]
fn cw_do_events() {
    if let Some(session) = crate::core_api::session() {
        session.do_events();
    }
}

/// `eventDirectorCallNotify(handler, args)`.
#[pyfunction]
#[pyo3(name = "eventDirectorCallNotify")]
fn event_director_call_notify<'py>(
    py: Python<'py>,
    handler: &Bound<'py, PyAny>,
    args: &Bound<'py, PyAny>,
) -> PyResult<Bound<'py, PyAny>> {
    let sys = py.import("sys")?;
    let is_true = |name: &str| {
        sys.getattr(name)
            .map(|value| value.is(PyBool::new(py, true).to_owned()))
            .unwrap_or(false)
    };
    if is_true("debugging") && !is_true("debugger_running") {
        let bridge = py.import(super::DEBUG_BRIDGE)?;
        let notify = handler.getattr("notify")?;
        return bridge.call_method1("debug_callback", (notify, args));
    }
    handler.call_method1("notify", (args,))
}

/// The native module, made once per interpreter.
pub(crate) fn make_module(py: Python<'_>) -> PyResult<Bound<'_, PyModule>> {
    let module = PyModule::new(py, "cw._core")?;
    module.add_class::<Handle>()?;
    module.add_class::<PyDirector>()?;
    module.add_function(wrap_pyfunction!(_get, &module)?)?;
    module.add_function(wrap_pyfunction!(_set, &module)?)?;
    module.add_function(wrap_pyfunction!(_call, &module)?)?;
    module.add_function(wrap_pyfunction!(_static, &module)?)?;
    module.add_function(wrap_pyfunction!(_eq, &module)?)?;
    module.add_function(wrap_pyfunction!(_ne, &module)?)?;
    module.add_function(wrap_pyfunction!(_schema, &module)?)?;
    module.add_function(wrap_pyfunction!(_new_director, &module)?)?;
    module.add_function(wrap_pyfunction!(_disown, &module)?)?;
    module.add_function(wrap_pyfunction!(_handler_notify, &module)?)?;
    module.add_function(wrap_pyfunction!(cw_terminate, &module)?)?;
    module.add_function(wrap_pyfunction!(get_cw_auto_terminate, &module)?)?;
    module.add_function(wrap_pyfunction!(set_cw_auto_terminate, &module)?)?;
    module.add_function(wrap_pyfunction!(cw_do_events, &module)?)?;
    module.add_function(wrap_pyfunction!(event_director_call_notify, &module)?)?;
    let helper = PyModule::from_code(
        py,
        c_str(include_str!("proxy.py")).as_c_str(),
        c"cw/_proxy.py",
        c"cw._proxy",
    )?;
    let _ = PROXY.set(helper.clone().unbind());
    module.add("_populate", helper.getattr("populate")?)?;
    Ok(module)
}

fn c_str(text: &str) -> std::ffi::CString {
    std::ffi::CString::new(text).unwrap_or_default()
}
