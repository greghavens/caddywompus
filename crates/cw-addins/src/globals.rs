//! The module-level functions the core module attaches to the `cw` package, and the
//! debugger-aware notify helper.
//!
//! * `cw.autoTerminate(value=None)`: the getter branch is chosen by an equality test
//!   against `None`, so anything that compares equal to `None` reads the flag; an exact
//!   `bool` sets it (and the call returns `None`); any other value is a `TypeError` that
//!   leaves the flag unchanged. An exception raised by the comparison itself propagates
//!   before either branch runs.
//! * `cw.terminate()` ends the calling program: its `stop` runs if defined, then the
//!   program is unloaded.
//! * `cw.doEvents()` processes pending idle work (queued runs, custom events) so the UI
//!   can repaint and queued events are delivered.
//! * `cw.core.eventDirectorCallNotify(handler, args)` calls `handler.notify(args)`, except
//!   while a debug session is active and its debugger is not yet running, where it goes
//!   through the debugger bridge; when the bridge cannot be imported the import error is
//!   raised and `notify` is not called. Ordinary event delivery never uses it.

use crate::binding::{BindingError, BindingResult, Value};
use crate::hosts::ProgramRuntime;

/// The argument given to `cw.autoTerminate`.
#[derive(Clone, Debug, PartialEq)]
pub enum AutoTerminateArgument {
    /// No argument.
    Missing,
    /// A value.
    Given(Value),
    /// A value whose `== None` comparison raises this error.
    ComparisonRaises(BindingError),
}

/// `cw.autoTerminate`: `Ok(Some(flag))` from the getter, `Ok(None)` from the setter.
pub fn auto_terminate(
    runtime: &ProgramRuntime,
    argument: &AutoTerminateArgument,
) -> BindingResult<Option<bool>> {
    match argument {
        AutoTerminateArgument::Missing => Ok(Some(runtime.auto_terminate())),
        AutoTerminateArgument::ComparisonRaises(error) => Err(error.clone()),
        AutoTerminateArgument::Given(value) if value.equals_none() => {
            Ok(Some(runtime.auto_terminate()))
        }
        AutoTerminateArgument::Given(Value::Bool(flag)) => {
            runtime.set_auto_terminate(*flag);
            Ok(None)
        }
        AutoTerminateArgument::Given(other) => Err(BindingError::Type(format!(
            "argument 1 of autoTerminate must be a bool, not {}",
            other.type_name()
        ))),
    }
}

/// `cw.terminate()`.
pub fn terminate(runtime: &ProgramRuntime) {
    runtime.request_terminate();
}

/// The Python process flags the debugger helper reads.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DebugFlags {
    /// `sys.debugging is True`.
    pub debugging: bool,
    /// `sys.debugger_running is True`.
    pub debugger_running: bool,
}

impl DebugFlags {
    /// Whether calls go through the debugger bridge.
    #[must_use]
    pub const fn uses_bridge(self) -> bool {
        self.debugging && !self.debugger_running
    }
}

/// The debugger bridge module.
pub trait DebugBridge {
    /// Imports the bridge; an error when it is not importable.
    fn import(&mut self) -> BindingResult<()>;

    /// Calls `function` under the debugger.
    fn debug_callback(&mut self, function: &mut dyn FnMut());
}

/// `cw.core.eventDirectorCallNotify(handler, args)`.
pub fn event_director_call_notify(
    flags: DebugFlags,
    bridge: &mut dyn DebugBridge,
    notify: &mut dyn FnMut(),
) -> BindingResult<()> {
    if flags.uses_bridge() {
        bridge.import()?;
        bridge.debug_callback(notify);
    } else {
        notify();
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn auto_terminate_getter_setter_and_strict_bool() {
        let runtime = ProgramRuntime::new(true);
        assert_eq!(
            auto_terminate(&runtime, &AutoTerminateArgument::Missing),
            Ok(Some(true))
        );
        assert_eq!(
            auto_terminate(&runtime, &AutoTerminateArgument::Given(Value::None)),
            Ok(Some(true))
        );
        assert_eq!(
            auto_terminate(&runtime, &AutoTerminateArgument::Given(Value::Bool(false))),
            Ok(None)
        );
        assert!(!runtime.auto_terminate());
        let refused = auto_terminate(&runtime, &AutoTerminateArgument::Given(Value::Int(1)));
        assert_eq!(refused.unwrap_err().python_class(), "TypeError");
        assert!(!runtime.auto_terminate());
        let raising = BindingError::Runtime("compare failed".into());
        assert_eq!(
            auto_terminate(
                &runtime,
                &AutoTerminateArgument::ComparisonRaises(raising.clone())
            ),
            Err(raising)
        );
        assert!(!runtime.auto_terminate());
    }

    #[test]
    fn terminate_requests_the_end() {
        let runtime = ProgramRuntime::new(false);
        terminate(&runtime);
        assert!(runtime.is_terminate_requested());
        assert!(runtime.take_terminate_request());
        assert!(!runtime.is_terminate_requested());
    }

    struct Bridge {
        importable: bool,
        calls: usize,
    }

    impl DebugBridge for Bridge {
        fn import(&mut self) -> BindingResult<()> {
            if self.importable {
                Ok(())
            } else {
                Err(BindingError::Import("no debugger bridge".into()))
            }
        }

        fn debug_callback(&mut self, function: &mut dyn FnMut()) {
            self.calls += 1;
            function();
        }
    }

    #[test]
    fn notify_goes_through_the_bridge_only_while_debugging() {
        let mut notified = 0;
        let mut bridge = Bridge {
            importable: true,
            calls: 0,
        };
        event_director_call_notify(DebugFlags::default(), &mut bridge, &mut || notified += 1)
            .unwrap();
        assert_eq!((notified, bridge.calls), (1, 0));
        let debugging = DebugFlags {
            debugging: true,
            debugger_running: false,
        };
        event_director_call_notify(debugging, &mut bridge, &mut || notified += 1).unwrap();
        assert_eq!((notified, bridge.calls), (2, 1));
        let running = DebugFlags {
            debugging: true,
            debugger_running: true,
        };
        event_director_call_notify(running, &mut bridge, &mut || notified += 1).unwrap();
        assert_eq!((notified, bridge.calls), (3, 1));
        let mut broken = Bridge {
            importable: false,
            calls: 0,
        };
        let error =
            event_director_call_notify(debugging, &mut broken, &mut || notified += 1).unwrap_err();
        assert_eq!(error.python_class(), "ImportError");
        assert_eq!(notified, 3);
    }
}
