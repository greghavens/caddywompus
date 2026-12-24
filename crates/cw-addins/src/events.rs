//! The event model programs subscribe to.
//!
//! Every API event has handlers with a single `notify(args)` member. Four rules shape the
//! host side:
//!
//! * **`add` does not keep a handler alive.** An event holds only a weak reference; when the
//!   program drops its last reference the handler leaves the event and later fires skip it
//!   silently. A host that kept unreferenced handlers alive would not be at parity.
//! * **Handlers belong to the program that added them.** The add records the active script
//!   (the program whose code is running), every handler call runs with its owner pushed as
//!   the active script, and stopping a program releases every handler it registered,
//!   whatever the program itself did in `stop`.
//! * **One call per handler per delivery.** `add` always appends (and returns true), so a
//!   handler can be listed twice, yet each delivery calls it once; `remove` drops every
//!   entry of the handler (and returns true). After each call the list is searched again,
//!   so a handler added during a delivery is called in it and one removed before its turn
//!   is not.
//! * **Custom events hand work to the main thread.** `fireCustomEvent` may be called from any
//!   thread; it only queues a task (and always returns false). The task runs when the host
//!   processes idle work, looks the id up at that moment and drops the task when the id is
//!   no longer registered.

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, VecDeque};
use std::fmt;
use std::rc::{Rc, Weak};
use std::sync::{Arc, Mutex};

use crate::error::{AddinError, AddinResult, api};

/// A program's handler for events whose arguments are `A`.
pub trait EventHandler<A> {
    /// Called once per delivery.
    fn notify(&self, args: &A);
}

/// The id of the program on whose behalf code runs, with the reason it was pushed
/// (`run`, `stop`, an event name, or an external caller's tag).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ActiveScript {
    /// The program's id: its entry path.
    pub id: String,
    /// Why it was pushed.
    pub tag: String,
}

/// The stack of active programs. Command definitions, custom-feature definitions and event
/// handlers created while a program is on top are owned by that program.
#[derive(Clone, Debug, Default)]
pub struct ActiveScriptStack {
    stack: Rc<RefCell<Vec<ActiveScript>>>,
}

impl ActiveScriptStack {
    /// An empty stack.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Pushes a program.
    pub fn push(&self, id: impl Into<String>, tag: impl Into<String>) {
        self.stack.borrow_mut().push(ActiveScript {
            id: id.into(),
            tag: tag.into(),
        });
    }

    /// Pops the top program.
    pub fn pop(&self) -> Option<ActiveScript> {
        self.stack.borrow_mut().pop()
    }

    /// The program on top, if any.
    #[must_use]
    pub fn active(&self) -> Option<String> {
        self.stack.borrow().last().map(|entry| entry.id.clone())
    }

    /// The whole stack, bottom first.
    #[must_use]
    pub fn entries(&self) -> Vec<ActiveScript> {
        self.stack.borrow().clone()
    }

    /// Runs `body` with `id` pushed, popping it afterwards (also when `body` panics, so a
    /// failing handler never leaves its owner active).
    pub fn with<R>(&self, id: &str, tag: &str, body: impl FnOnce() -> R) -> R {
        struct PopOnExit<'a>(&'a ActiveScriptStack);
        impl Drop for PopOnExit<'_> {
            fn drop(&mut self) {
                self.0.pop();
            }
        }
        self.push(id, tag);
        let _pop = PopOnExit(self);
        body()
    }
}

/// One connected handler, as the event-handler listing reports it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HandlerListing {
    /// The event's name.
    pub event: String,
    /// The owning program, if a program was active when the handler was added.
    pub owner: Option<String>,
}

trait AnyEvent {
    fn release_owner(&self, owner: &str) -> usize;
    fn listing(&self) -> Vec<HandlerListing>;
}

struct Registration<A> {
    handler: Weak<dyn EventHandler<A>>,
    owner: Option<String>,
}

struct EventState<A> {
    name: String,
    registrations: Vec<Registration<A>>,
}

impl<A> EventState<A> {
    fn prune(&mut self) {
        self.registrations
            .retain(|registration| registration.handler.strong_count() > 0);
    }
}

impl<A> AnyEvent for RefCell<EventState<A>> {
    fn release_owner(&self, owner: &str) -> usize {
        let mut state = self.borrow_mut();
        let before = state.registrations.len();
        state
            .registrations
            .retain(|registration| registration.owner.as_deref() != Some(owner));
        before - state.registrations.len()
    }

    fn listing(&self) -> Vec<HandlerListing> {
        let mut state = self.borrow_mut();
        state.prune();
        state
            .registrations
            .iter()
            .map(|registration| HandlerListing {
                event: state.name.clone(),
                owner: registration.owner.clone(),
            })
            .collect()
    }
}

/// The shared bookkeeping of every event: the active-program stack and a weak list of all
/// events, so stopping a program can release its handlers everywhere.
#[derive(Clone, Default)]
pub struct EventHub {
    active: ActiveScriptStack,
    events: Rc<RefCell<Vec<Weak<dyn AnyEvent>>>>,
}

impl fmt::Debug for EventHub {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("EventHub")
            .field("active", &self.active)
            .field("events", &self.events.borrow().len())
            .finish()
    }
}

impl EventHub {
    /// A hub with no events.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The active-program stack.
    #[must_use]
    pub fn active_scripts(&self) -> &ActiveScriptStack {
        &self.active
    }

    /// A new event with this name.
    #[must_use]
    pub fn create_event<A: 'static>(&self, name: impl Into<String>) -> Event<A> {
        let state = Rc::new(RefCell::new(EventState {
            name: name.into(),
            registrations: Vec::new(),
        }));
        let erased: Rc<dyn AnyEvent> = state.clone();
        let mut events = self.events.borrow_mut();
        events.retain(|event| event.strong_count() > 0);
        events.push(Rc::downgrade(&erased));
        Event {
            state,
            hub: self.clone(),
        }
    }

    /// Releases every handler `owner` registered, on every live event; returns how many
    /// were released.
    pub fn release_all_handlers(&self, owner: &str) -> usize {
        self.live_events()
            .iter()
            .map(|event| event.release_owner(owner))
            .sum()
    }

    /// Every connected handler, optionally only those of one program, event by event in
    /// creation order and handlers in add order.
    #[must_use]
    pub fn handler_listing(&self, owner: Option<&str>) -> Vec<HandlerListing> {
        self.live_events()
            .iter()
            .flat_map(|event| event.listing())
            .filter(|entry| owner.is_none_or(|owner| entry.owner.as_deref() == Some(owner)))
            .collect()
    }

    /// The connected handlers grouped by event object: each live event that has handlers,
    /// in creation order, with its name and the owners of its handlers in add order.
    #[must_use]
    pub fn handler_groups(&self) -> Vec<(String, Vec<Option<String>>)> {
        self.live_events()
            .iter()
            .filter_map(|event| {
                let listing = event.listing();
                let name = listing.first()?.event.clone();
                Some((name, listing.into_iter().map(|entry| entry.owner).collect()))
            })
            .collect()
    }

    fn live_events(&self) -> Vec<Rc<dyn AnyEvent>> {
        self.events
            .borrow()
            .iter()
            .filter_map(Weak::upgrade)
            .collect()
    }
}

/// An API event with arguments `A`.
pub struct Event<A> {
    state: Rc<RefCell<EventState<A>>>,
    hub: EventHub,
}

impl<A> Clone for Event<A> {
    fn clone(&self) -> Self {
        Self {
            state: Rc::clone(&self.state),
            hub: self.hub.clone(),
        }
    }
}

impl<A> fmt::Debug for Event<A> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let state = self.state.borrow();
        f.debug_struct("Event")
            .field("name", &state.name)
            .field("handlers", &state.registrations.len())
            .finish()
    }
}

impl<A: 'static> Event<A> {
    /// The event's name.
    #[must_use]
    pub fn name(&self) -> String {
        self.state.borrow().name.clone()
    }

    /// Whether two values are the same event object.
    #[must_use]
    pub fn same_event(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.state, &other.state)
    }

    /// Attaches a handler without keeping it alive; the active program becomes the owner of
    /// this entry. Every call appends an entry, so a handler added twice is listed twice
    /// (it is still notified once per delivery). Always returns true.
    pub fn add(&self, handler: &Rc<dyn EventHandler<A>>) -> bool {
        let mut state = self.state.borrow_mut();
        state.prune();
        state.registrations.push(Registration {
            handler: Rc::downgrade(handler),
            owner: self.hub.active.active(),
        });
        true
    }

    /// Detaches every entry of a handler. Always returns true, also when the handler was
    /// not attached.
    pub fn remove(&self, handler: &Rc<dyn EventHandler<A>>) -> bool {
        let mut state = self.state.borrow_mut();
        let weak = Rc::downgrade(handler);
        state
            .registrations
            .retain(|registration| !Weak::ptr_eq(&registration.handler, &weak));
        state.prune();
        true
    }

    /// The number of entries whose handler is still alive.
    #[must_use]
    pub fn handler_count(&self) -> usize {
        let mut state = self.state.borrow_mut();
        state.prune();
        state.registrations.len()
    }

    /// Delivers `args`, each handler at most once, with the owner of its entry pushed as
    /// the active program. After every call the list is searched again from the start for
    /// the first live handler not yet notified in this delivery, so a handler removed (or
    /// released, or dropped) before its turn is skipped and a handler added during the
    /// delivery is still called in it. Returns how many handlers were called.
    pub fn fire(&self, args: &A) -> usize {
        let name = self.name();
        let mut notified: Vec<Weak<dyn EventHandler<A>>> = Vec::new();
        loop {
            let next = {
                let mut state = self.state.borrow_mut();
                state.prune();
                state.registrations.iter().find_map(|registration| {
                    let done = notified
                        .iter()
                        .any(|seen| Weak::ptr_eq(seen, &registration.handler));
                    if done {
                        return None;
                    }
                    let handler = registration.handler.upgrade()?;
                    Some((
                        handler,
                        registration.handler.clone(),
                        registration.owner.clone(),
                    ))
                })
            };
            let Some((handler, weak, owner)) = next else {
                break;
            };
            notified.push(weak);
            match owner {
                Some(owner) => self.hub.active.with(&owner, &name, || handler.notify(args)),
                None => handler.notify(args),
            }
        }
        notified.len()
    }
}

/// The arguments of a custom event.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CustomEventArgs {
    /// The id the event was fired with.
    pub event_id: String,
    /// The payload given to `fireCustomEvent`.
    pub additional_info: String,
}

/// A queued custom-event delivery.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CustomEventTask {
    /// The id it was fired with.
    pub event_id: String,
    /// The payload.
    pub additional_info: String,
    /// Whether the caller was on the main thread.
    pub from_main_thread: bool,
}

/// The cross-thread side of the custom-event queue: clone it into worker threads.
#[derive(Clone, Debug, Default)]
pub struct CustomEventSender {
    queue: Arc<Mutex<VecDeque<CustomEventTask>>>,
}

impl CustomEventSender {
    /// `fireCustomEvent` from any thread: an empty id is a code-3 error; otherwise the task
    /// is queued without checking the id, and the result is always false.
    pub fn fire(&self, event_id: &str, additional_info: &str) -> AddinResult<bool> {
        self.fire_from(event_id, additional_info, false)
    }

    fn fire_from(
        &self,
        event_id: &str,
        additional_info: &str,
        from_main_thread: bool,
    ) -> AddinResult<bool> {
        api(|| {
            check_event_id(event_id)?;
            self.queue
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .push_back(CustomEventTask {
                    event_id: event_id.to_owned(),
                    additional_info: additional_info.to_owned(),
                    from_main_thread,
                });
            Ok(false)
        })
    }

    fn drain(&self) -> Vec<CustomEventTask> {
        self.queue
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .drain(..)
            .collect()
    }

    /// The number of queued deliveries.
    #[must_use]
    pub fn pending(&self) -> usize {
        self.queue
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .len()
    }
}

fn check_event_id(event_id: &str) -> AddinResult<()> {
    if event_id.is_empty() {
        Err(AddinError::bad_call("the custom event id is empty"))
    } else {
        Ok(())
    }
}

/// The application's custom-event table.
#[derive(Debug)]
pub struct CustomEvents {
    hub: EventHub,
    table: RefCell<BTreeMap<String, Weak<RefCell<EventState<CustomEventArgs>>>>>,
    sender: CustomEventSender,
    delivering: Cell<bool>,
}

impl CustomEvents {
    /// An empty table using `hub` for handler ownership.
    #[must_use]
    pub fn new(hub: EventHub) -> Self {
        Self {
            hub,
            table: RefCell::new(BTreeMap::new()),
            sender: CustomEventSender::default(),
            delivering: Cell::new(false),
        }
    }

    /// The thread-safe sender worker threads fire through.
    #[must_use]
    pub fn sender(&self) -> CustomEventSender {
        self.sender.clone()
    }

    /// `registerCustomEvent`: an empty id is a code-3 error. A second registration of a live
    /// id returns the same event object (its handlers stay attached); when the earlier event
    /// object no longer exists a fresh one is made for the id.
    pub fn register(&self, event_id: &str) -> AddinResult<Event<CustomEventArgs>> {
        api(|| {
            check_event_id(event_id)?;
            let mut table = self.table.borrow_mut();
            if let Some(state) = table.get(event_id).and_then(Weak::upgrade) {
                return Ok(Event {
                    state,
                    hub: self.hub.clone(),
                });
            }
            let event = self.hub.create_event(event_id);
            table.insert(event_id.to_owned(), Rc::downgrade(&event.state));
            Ok(event)
        })
    }

    /// `fireCustomEvent` on the main thread; see [`CustomEventSender::fire`].
    pub fn fire(&self, event_id: &str, additional_info: &str) -> AddinResult<bool> {
        self.sender.fire_from(event_id, additional_info, true)
    }

    /// `unregisterCustomEvent`: an empty id is a code-3 error; otherwise the id is erased and
    /// the result is true, also when it was never registered.
    pub fn unregister(&self, event_id: &str) -> AddinResult<bool> {
        api(|| {
            check_event_id(event_id)?;
            self.table.borrow_mut().remove(event_id);
            Ok(true)
        })
    }

    /// The live event registered under an id, without the checks of a public member.
    #[must_use]
    pub fn live_event(&self, event_id: &str) -> Option<Event<CustomEventArgs>> {
        let state = self.table.borrow().get(event_id).and_then(Weak::upgrade)?;
        Some(Event {
            state,
            hub: self.hub.clone(),
        })
    }

    /// Whether an id is registered with a live event.
    #[must_use]
    pub fn is_registered(&self, event_id: &str) -> bool {
        self.table
            .borrow()
            .get(event_id)
            .is_some_and(|state| state.strong_count() > 0)
    }

    /// Runs the queued deliveries in fire order (the idle turn, or `doEvents`). Each task
    /// looks its id up now; an id that is no longer registered drops the task. Tasks queued
    /// by handlers during this turn wait for the next one. Returns how many tasks reached a
    /// live event.
    pub fn process_idle(&self) -> usize {
        struct EndDelivery<'a>(&'a Cell<bool>);
        impl Drop for EndDelivery<'_> {
            fn drop(&mut self) {
                self.0.set(false);
            }
        }
        if self.delivering.replace(true) {
            return 0;
        }
        // The guard ends the delivery on every exit, a panicking handler included.
        let _end = EndDelivery(&self.delivering);
        let mut delivered = 0;
        for task in self.sender.drain() {
            let state = self
                .table
                .borrow()
                .get(&task.event_id)
                .and_then(Weak::upgrade);
            let Some(state) = state else {
                continue;
            };
            let event = Event {
                state,
                hub: self.hub.clone(),
            };
            event.fire(&CustomEventArgs {
                event_id: task.event_id,
                additional_info: task.additional_info,
            });
            delivered += 1;
        }
        delivered
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Counter {
        name: &'static str,
        log: Rc<RefCell<Vec<String>>>,
        hub: EventHub,
    }

    impl EventHandler<CustomEventArgs> for Counter {
        fn notify(&self, args: &CustomEventArgs) {
            let active = self.hub.active_scripts().active().unwrap_or_default();
            self.log
                .borrow_mut()
                .push(format!("{}:{}:{}", self.name, args.additional_info, active));
        }
    }

    fn counter(
        name: &'static str,
        log: &Rc<RefCell<Vec<String>>>,
        hub: &EventHub,
    ) -> Rc<dyn EventHandler<CustomEventArgs>> {
        Rc::new(Counter {
            name,
            log: Rc::clone(log),
            hub: hub.clone(),
        })
    }

    fn args(info: &str) -> CustomEventArgs {
        CustomEventArgs {
            event_id: "id".to_owned(),
            additional_info: info.to_owned(),
        }
    }

    #[test]
    fn dropped_handlers_stop_firing() {
        let hub = EventHub::new();
        let log = Rc::new(RefCell::new(Vec::new()));
        let event = hub.create_event::<CustomEventArgs>("e");
        let kept = counter("kept", &log, &hub);
        let dropped = counter("dropped", &log, &hub);
        assert!(event.add(&kept));
        assert!(event.add(&dropped));
        assert_eq!(event.fire(&args("1")), 2);
        drop(dropped);
        assert_eq!(event.handler_count(), 1);
        assert_eq!(event.fire(&args("2")), 1);
        assert_eq!(*log.borrow(), ["kept:1:", "dropped:1:", "kept:2:"]);
    }

    #[test]
    fn add_appends_and_remove_drops_every_entry() {
        let hub = EventHub::new();
        let log = Rc::new(RefCell::new(Vec::new()));
        let event = hub.create_event::<CustomEventArgs>("e");
        let handler = counter("h", &log, &hub);
        assert!(event.add(&handler));
        assert!(event.add(&handler));
        assert_eq!(event.handler_count(), 2);
        // Listed twice, notified once.
        assert_eq!(event.fire(&args("x")), 1);
        assert_eq!(*log.borrow(), ["h:x:"]);
        assert!(event.remove(&handler));
        assert_eq!(event.handler_count(), 0);
        assert!(event.remove(&handler));
        assert_eq!(event.fire(&args("y")), 0);
    }

    struct Adder {
        event: RefCell<Option<Event<CustomEventArgs>>>,
        late: Rc<dyn EventHandler<CustomEventArgs>>,
    }

    impl EventHandler<CustomEventArgs> for Adder {
        fn notify(&self, _args: &CustomEventArgs) {
            if let Some(event) = self.event.borrow().as_ref() {
                event.add(&self.late);
            }
        }
    }

    #[test]
    fn a_handler_added_during_delivery_is_called_in_it() {
        let hub = EventHub::new();
        let log = Rc::new(RefCell::new(Vec::new()));
        let event = hub.create_event::<CustomEventArgs>("e");
        let late = counter("late", &log, &hub);
        let adder = Rc::new(Adder {
            event: RefCell::new(Some(event.clone())),
            late: Rc::clone(&late),
        });
        let adder_handler: Rc<dyn EventHandler<CustomEventArgs>> = adder.clone();
        event.add(&adder_handler);
        assert_eq!(event.fire(&args("1")), 2);
        assert_eq!(*log.borrow(), ["late:1:"]);
        // The second delivery adds `late` again: still one call for it.
        assert_eq!(event.fire(&args("2")), 2);
        assert_eq!(*log.borrow(), ["late:1:", "late:2:"]);
        adder.event.borrow_mut().take();
    }

    #[test]
    fn handlers_run_as_their_owner_and_are_released_on_stop() {
        let hub = EventHub::new();
        let log = Rc::new(RefCell::new(Vec::new()));
        let event = hub.create_event::<CustomEventArgs>("e");
        let a = counter("a", &log, &hub);
        let b = counter("b", &log, &hub);
        hub.active_scripts()
            .with("/p/A/A.py", "run", || event.add(&a));
        hub.active_scripts()
            .with("/p/B/B.py", "run", || event.add(&b));
        event.fire(&args("1"));
        assert_eq!(*log.borrow(), ["a:1:/p/A/A.py", "b:1:/p/B/B.py"]);
        assert_eq!(hub.handler_listing(Some("/p/A/A.py")).len(), 1);
        assert_eq!(hub.handler_listing(None).len(), 2);
        assert_eq!(hub.release_all_handlers("/p/A/A.py"), 1);
        assert_eq!(hub.handler_listing(None).len(), 1);
        log.borrow_mut().clear();
        event.fire(&args("2"));
        assert_eq!(*log.borrow(), ["b:2:/p/B/B.py"]);
        // The program still holds `a`, yet the event no longer calls it.
        drop(a);
        assert!(hub.active_scripts().active().is_none());
    }

    struct Remover {
        event: RefCell<Option<Event<CustomEventArgs>>>,
        victim: RefCell<Option<Rc<dyn EventHandler<CustomEventArgs>>>>,
    }

    impl EventHandler<CustomEventArgs> for Remover {
        fn notify(&self, _args: &CustomEventArgs) {
            if let (Some(event), Some(victim)) =
                (self.event.borrow().as_ref(), self.victim.borrow().as_ref())
            {
                event.remove(victim);
            }
        }
    }

    #[test]
    fn a_handler_removed_during_delivery_is_skipped() {
        let hub = EventHub::new();
        let log = Rc::new(RefCell::new(Vec::new()));
        let event = hub.create_event::<CustomEventArgs>("e");
        let victim = counter("victim", &log, &hub);
        let remover = Rc::new(Remover {
            event: RefCell::new(Some(event.clone())),
            victim: RefCell::new(Some(Rc::clone(&victim))),
        });
        let remover_handler: Rc<dyn EventHandler<CustomEventArgs>> = remover.clone();
        event.add(&remover_handler);
        event.add(&victim);
        assert_eq!(event.fire(&args("x")), 1);
        assert!(log.borrow().is_empty());
        remover.event.borrow_mut().take();
    }

    #[test]
    fn custom_event_registration_reuses_a_live_event() {
        let hub = EventHub::new();
        let events = CustomEvents::new(hub.clone());
        let log = Rc::new(RefCell::new(Vec::new()));
        let first = events.register("upd").unwrap();
        let handler = counter("h", &log, &hub);
        first.add(&handler);
        let second = events.register("upd").unwrap();
        assert!(first.same_event(&second));
        assert_eq!(second.handler_count(), 1);
        drop(first);
        drop(second);
        assert!(!events.is_registered("upd"));
        let third = events.register("upd").unwrap();
        assert_eq!(third.handler_count(), 0);
    }

    #[test]
    fn empty_ids_are_bad_calls() {
        let events = CustomEvents::new(EventHub::new());
        assert_eq!(events.register("").unwrap_err().code().value(), 3);
        assert_eq!(crate::error::last_error().0, 3);
        assert_eq!(events.fire("", "x").unwrap_err().code().value(), 3);
        assert_eq!(events.unregister("").unwrap_err().code().value(), 3);
    }

    #[test]
    fn fire_queues_returns_false_and_delivers_at_idle() {
        let hub = EventHub::new();
        let events = CustomEvents::new(hub.clone());
        let log = Rc::new(RefCell::new(Vec::new()));
        let event = events.register("job").unwrap();
        let handler = counter("h", &log, &hub);
        event.add(&handler);
        assert_eq!(events.fire("job", "a"), Ok(false));
        assert_eq!(events.fire("unknown", "b"), Ok(false));
        assert!(log.borrow().is_empty());
        assert_eq!(events.process_idle(), 1);
        assert_eq!(*log.borrow(), ["h:a:"]);
        // Fired, then unregistered before the idle turn: dropped.
        events.fire("job", "c").unwrap();
        assert_eq!(events.unregister("job"), Ok(true));
        assert_eq!(events.unregister("never"), Ok(true));
        assert_eq!(events.process_idle(), 0);
        assert_eq!(log.borrow().len(), 1);
    }

    #[test]
    fn worker_threads_fire_through_the_sender_in_order() {
        let hub = EventHub::new();
        let events = CustomEvents::new(hub.clone());
        let log = Rc::new(RefCell::new(Vec::new()));
        let event = events.register("w").unwrap();
        let handler = counter("h", &log, &hub);
        event.add(&handler);
        let sender = events.sender();
        std::thread::spawn(move || {
            for index in 0..3 {
                assert_eq!(sender.fire("w", &index.to_string()), Ok(false));
            }
        })
        .join()
        .unwrap();
        assert_eq!(events.sender().pending(), 3);
        assert_eq!(events.process_idle(), 3);
        assert_eq!(*log.borrow(), ["h:0:", "h:1:", "h:2:"]);
    }

    struct Panicking;

    impl EventHandler<CustomEventArgs> for Panicking {
        fn notify(&self, _args: &CustomEventArgs) {
            panic!("handler failed");
        }
    }

    #[test]
    fn a_panicking_handler_leaves_no_active_program_and_no_stuck_delivery() {
        let hub = EventHub::new();
        let events = CustomEvents::new(hub.clone());
        let event = events.register("p").unwrap();
        let handler: Rc<dyn EventHandler<CustomEventArgs>> = Rc::new(Panicking);
        hub.active_scripts()
            .with("/p/A/A.py", "run", || event.add(&handler));
        events.fire("p", "x").unwrap();
        let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            events.process_idle();
        }));
        assert!(outcome.is_err());
        // The owner pushed for the call was popped while unwinding.
        assert_eq!(hub.active_scripts().active(), None);
        // The next idle turn delivers again instead of returning at once.
        event.remove(&handler);
        let log = Rc::new(RefCell::new(Vec::new()));
        let counted = counter("h", &log, &hub);
        event.add(&counted);
        events.fire("p", "y").unwrap();
        assert_eq!(events.process_idle(), 1);
        assert_eq!(*log.borrow(), ["h:y:"]);
    }
}
