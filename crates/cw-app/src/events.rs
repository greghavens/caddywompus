//! Events and handlers (core-app-ui.md §2.6, §5.4).
//!
//! An [`Event`] has a name and a list of handlers. `add` and `remove` return true on
//! success; adding a handler that is already connected succeeds and leaves it connected
//! once, so one firing calls it once. The event holds its handlers weakly: dropping the
//! last [`EventHandler`] clone disconnects it from every event it was added to without an
//! explicit `remove`, and no callback runs on a dropped handler. Handlers run in the order
//! they were added; a handler added or removed while the event fires takes effect at the
//! next firing.

use std::cell::RefCell;
use std::fmt;
use std::rc::{Rc, Weak};

type Callback<A> = RefCell<dyn FnMut(&mut A)>;

/// A client handler for events whose arguments are `A`. Clones share one handler.
pub struct EventHandler<A> {
    inner: Rc<Callback<A>>,
}

impl<A> Clone for EventHandler<A> {
    fn clone(&self) -> Self {
        Self {
            inner: Rc::clone(&self.inner),
        }
    }
}

impl<A> fmt::Debug for EventHandler<A> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("EventHandler").finish_non_exhaustive()
    }
}

impl<A: 'static> EventHandler<A> {
    /// A handler that runs `notify` for each firing.
    pub fn new(notify: impl FnMut(&mut A) + 'static) -> Self {
        let cell: Rc<Callback<A>> = Rc::new(RefCell::new(notify));
        Self { inner: cell }
    }
}

/// One event: a name and the connected handlers.
pub struct Event<A> {
    name: String,
    handlers: Vec<Weak<Callback<A>>>,
}

impl<A> fmt::Debug for Event<A> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Event")
            .field("name", &self.name)
            .field("handlers", &self.handler_count())
            .finish()
    }
}

impl<A> Event<A> {
    /// An event without handlers.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            handlers: Vec::new(),
        }
    }

    /// The event's name (for example `DocumentOpening`).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Connects a handler; true on success (also when it was already connected).
    pub fn add(&mut self, handler: &EventHandler<A>) -> bool {
        self.prune();
        let present = self
            .handlers
            .iter()
            .any(|w| w.upgrade().is_some_and(|h| Rc::ptr_eq(&h, &handler.inner)));
        if !present {
            self.handlers.push(Rc::downgrade(&handler.inner));
        }
        true
    }

    /// Disconnects a handler; false when it was not connected.
    pub fn remove(&mut self, handler: &EventHandler<A>) -> bool {
        self.prune();
        let before = self.handlers.len();
        self.handlers
            .retain(|w| w.upgrade().is_none_or(|h| !Rc::ptr_eq(&h, &handler.inner)));
        self.handlers.len() != before
    }

    /// The number of live connected handlers.
    #[must_use]
    pub fn handler_count(&self) -> usize {
        self.handlers
            .iter()
            .filter(|w| w.strong_count() > 0)
            .count()
    }

    fn prune(&mut self) {
        self.handlers.retain(|w| w.strong_count() > 0);
    }

    /// The live handlers at the moment of firing, in connection order.
    fn snapshot(&mut self) -> Vec<Rc<Callback<A>>> {
        self.prune();
        self.handlers.iter().filter_map(Weak::upgrade).collect()
    }

    /// Fires the event: every live handler runs once with `args`, in connection order. A
    /// handler that is already running (a re-entrant firing from inside itself) is skipped.
    pub fn fire(&mut self, args: &mut A) {
        for handler in self.snapshot() {
            if let Ok(mut f) = handler.try_borrow_mut() {
                f(args);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn add_twice_fires_once_and_remove_reports() {
        let mut event: Event<Vec<u32>> = Event::new("DocumentCreated");
        let h = EventHandler::new(|log: &mut Vec<u32>| log.push(1));
        assert!(event.add(&h));
        assert!(event.add(&h));
        assert_eq!(event.handler_count(), 1);
        let mut log = Vec::new();
        event.fire(&mut log);
        assert_eq!(log, [1]);
        assert!(event.remove(&h));
        assert!(!event.remove(&h));
        event.fire(&mut log);
        assert_eq!(log, [1]);
        assert_eq!(event.name(), "DocumentCreated");
    }

    #[test]
    fn dropping_the_handler_detaches_it() {
        let mut a: Event<Vec<u32>> = Event::new("A");
        let mut b: Event<Vec<u32>> = Event::new("B");
        let h = EventHandler::new(|log: &mut Vec<u32>| log.push(7));
        let keep = EventHandler::new(|log: &mut Vec<u32>| log.push(8));
        a.add(&h);
        b.add(&h);
        a.add(&keep);
        drop(h);
        let mut log = Vec::new();
        a.fire(&mut log);
        b.fire(&mut log);
        assert_eq!(log, [8]);
        assert_eq!(a.handler_count(), 1);
        assert_eq!(b.handler_count(), 0);
    }

    #[test]
    fn handlers_run_in_connection_order_and_share_clones() {
        let mut e: Event<Vec<u32>> = Event::new("E");
        let first = EventHandler::new(|log: &mut Vec<u32>| log.push(1));
        let second = EventHandler::new(|log: &mut Vec<u32>| log.push(2));
        e.add(&second);
        e.add(&first);
        let alias = first.clone();
        assert!(e.add(&alias));
        let mut log = Vec::new();
        e.fire(&mut log);
        assert_eq!(log, [2, 1]);
    }
}
