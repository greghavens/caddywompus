//! Timers belong to a script context. The idle queue holds only weak references so
//! unloading a program releases its V8 handles even if a timer never fires.
use super::{ProgramState, active, describe_exception, isolate, report, throw_script, with_active};
use crate::manager::{ScriptManager, SharedManager};
use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::rc::{Rc, Weak};
use std::time::{Duration, Instant};

struct Timer {
    deadline: Instant,
    repeat: Option<Duration>,
    callback: v8::Global<v8::Function>,
}
#[derive(Default)]
pub(super) struct Timers {
    pending: RefCell<BTreeMap<u32, Timer>>,
    last: Cell<u32>,
    delivering: Cell<bool>,
}

struct Owner {
    manager: Weak<RefCell<ScriptManager>>,
    program: Weak<ProgramState>,
}
thread_local! {
    static OWNERS: RefCell<Vec<Owner>> = const { RefCell::new(Vec::new()) };
}

fn programs(manager: &SharedManager) -> Vec<Rc<ProgramState>> {
    OWNERS.with_borrow_mut(|owners| {
        owners.retain(|owner| owner.manager.strong_count() > 0 && owner.program.strong_count() > 0);
        owners
            .iter()
            .filter(|owner| owner.manager.as_ptr() == Rc::as_ptr(manager))
            .filter_map(|owner| owner.program.upgrade())
            .collect()
    })
}

/// Time until the next script callback for this manager, for hosts that sleep between frames.
pub fn next_timer_delay(manager: &SharedManager) -> Option<Duration> {
    programs(manager)
        .iter()
        .filter_map(|state| state.timers.delay())
        .min()
}

pub(super) fn schedule(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let Some(state) = active() else { return };
    if state.prompt_log.borrow().is_some() {
        return throw_script(
            scope,
            &super::ScriptException::Type(
                "Background execution is unavailable in the prompt".into(),
            ),
        );
    }
    let callback = v8::Local::<v8::Function>::try_from(args.get(0));
    let delay = args.get(1);
    let millis = match crate::typescript::timer_delay(
        callback.is_ok(),
        if delay.is_number() {
            delay.number_value(scope)
        } else {
            None
        },
    ) {
        Ok(value) => value,
        Err(error) => return throw_script(scope, &error),
    };
    let timers = &state.timers;
    if timers.last.get() == 0
        && let Some(session) = crate::core_api::session()
    {
        OWNERS.with_borrow_mut(|owners| {
            owners.push(Owner {
                manager: Rc::downgrade(&session.manager),
                program: Rc::downgrade(&state),
            })
        });
    }
    let mut id = timers.last.get();
    let mut pending = timers.pending.borrow_mut();
    loop {
        id = id.wrapping_add(1).max(1);
        if !pending.contains_key(&id) {
            break;
        }
    }
    timers.last.set(id);
    let delay = Duration::from_millis(millis);
    if let Some(deadline) = Instant::now().checked_add(delay) {
        pending.insert(
            id,
            Timer {
                deadline,
                repeat: args.get(2).is_true().then_some(delay),
                callback: v8::Global::new(scope, callback.unwrap()),
            },
        );
    }
    rv.set_uint32(id);
}

pub(super) fn cancel(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    _rv: v8::ReturnValue<v8::Value>,
) {
    if let Some(state) = active()
        && args.get(0).is_uint32()
        && let Some(id) = args.get(0).uint32_value(scope)
    {
        state.timers.pending.borrow_mut().remove(&id);
    }
}

impl Timers {
    pub(super) fn clear(&self) {
        self.pending.borrow_mut().clear();
    }
    pub(super) fn delay(&self) -> Option<Duration> {
        self.pending
            .borrow()
            .values()
            .map(|timer| timer.deadline)
            .min()
            .map(|time| time.saturating_duration_since(Instant::now()))
    }
    pub(super) fn batch(&self, scope: &mut v8::PinScope, state: &ProgramState) -> usize {
        if self.delivering.replace(true) {
            return 0;
        }
        let now = Instant::now();
        let mut due: Vec<_> = self
            .pending
            .borrow()
            .iter()
            .filter(|(_, timer)| timer.deadline <= now)
            .map(|(&id, timer)| (timer.deadline, id))
            .collect();
        due.sort_unstable();
        let mut ran = 0;
        for (_, id) in due {
            // Recheck after every callback. It may cancel itself or the next callback.
            let Some(mut timer) = self.pending.borrow_mut().remove(&id) else {
                continue;
            };
            v8::scope!(let inner,scope);
            let callback = v8::Local::new(inner, &timer.callback);
            if let Some(deadline) = timer
                .repeat
                .and_then(|delay| Instant::now().checked_add(delay))
            {
                timer.deadline = deadline;
                self.pending.borrow_mut().insert(id, timer);
            }
            ran += 1;
            let catch = std::pin::pin!(v8::TryCatch::new(inner));
            let catch = &mut catch.init();
            let receiver = v8::undefined(catch).into();
            if callback.call(catch, receiver, &[]).is_none() {
                report(&describe_exception(catch, Some(&state.output)));
            }
            catch.perform_microtask_checkpoint();
        }
        self.delivering.set(false);
        ran
    }
}

pub(crate) fn poll_timers(manager: &SharedManager) -> usize {
    programs(manager)
        .into_iter()
        .map(|state| {
            if state.timers.delay() != Some(Duration::ZERO) {
                return 0;
            }
            let Some(context) = state.hooks.borrow().as_ref().map(|h| h.context.clone()) else {
                return 0;
            };
            with_active(&state, || {
                cw_features::error::outside_member_calls(|| {
                    let isolate = isolate();
                    v8::scope!(let scope,isolate);
                    let context = v8::Local::new(scope, context);
                    let scope = &mut v8::ContextScope::new(scope, context);
                    state.timers.batch(scope, &state)
                })
            })
        })
        .sum()
}

// Only a pending module evaluation keeps loading open. Bound the wait so a
// repeating timer cannot stall the host indefinitely.
pub(super) fn settle(
    scope: &mut v8::PinScope,
    state: &Rc<ProgramState>,
    promise: v8::Local<v8::Promise>,
) -> Result<(), String> {
    let limit = Instant::now() + Duration::from_secs(10);
    while promise.state() == v8::PromiseState::Pending {
        let Some(delay) = state.timers.delay() else {
            return Err("module evaluation did not settle".into());
        };
        if delay >= limit.saturating_duration_since(Instant::now()) {
            return Err("module evaluation timed out".into());
        }
        std::thread::sleep(delay);
        with_active(state, || state.timers.batch(scope, state));
    }
    Ok(())
}
