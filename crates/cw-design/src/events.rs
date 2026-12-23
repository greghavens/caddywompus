//! The local event surface (design-structure.md §20).
//!
//! The design API itself declares no event types: timeline, parameter and configuration
//! changes are observable through the application's generic events and by polling. This
//! crate offers a minimal local surface so an application (or an add-in host) can react
//! to design changes without polling: handlers subscribe to a design and receive every
//! [`DesignEvent`] after the change that caused it was applied.
//!
//! Delivery order inside one committed transaction: the change events of each operation
//! in operation order, then the compute events of the recompute that follows, then
//! [`DesignEvent::TransactionCommitted`], as in the reference application, where the
//! compute runs inside the transaction and the commit comes last. A failed operation
//! delivers nothing. A history rebuild (undo, redo, reload) delivers no
//! change events; it reports [`DesignEvent::Undone`], [`DesignEvent::Redone`] or
//! [`DesignEvent::DocumentOpened`] instead.

use std::fmt;

use crate::types::{
    ComponentKey, DesignIntent, DesignType, EntryKey, EntryKind, HealthState, OccurrenceKey,
    ParamKey,
};

/// One change notification.
#[derive(Clone, Debug, PartialEq)]
pub enum DesignEvent {
    /// A timeline entry was created.
    EntryAdded {
        /// The entry.
        entry: EntryKey,
        /// What it is.
        kind: EntryKind,
    },
    /// A timeline entry was deleted.
    EntryDeleted {
        /// The entry.
        entry: EntryKey,
    },
    /// A timeline entry (and its entity) was renamed.
    EntryRenamed {
        /// The entry.
        entry: EntryKey,
        /// The new name.
        name: String,
    },
    /// A timeline entry moved.
    EntryReordered {
        /// The entry.
        entry: EntryKey,
    },
    /// A timeline entry was suppressed or unsuppressed.
    EntrySuppressionChanged {
        /// The entry.
        entry: EntryKey,
        /// The new state.
        suppressed: bool,
    },
    /// A timeline group was collapsed, expanded or removed.
    GroupChanged {
        /// The group's entry.
        group: EntryKey,
    },
    /// The timeline marker moved (positions in timeline items).
    MarkerMoved {
        /// The position before the change.
        from: usize,
        /// The position after the change.
        to: usize,
    },
    /// An occurrence was created.
    OccurrenceAdded {
        /// The occurrence.
        occurrence: OccurrenceKey,
    },
    /// Pending occurrence positions changed (moved, captured or reverted).
    PositionsChanged,
    /// An occurrence was deleted.
    OccurrenceDeleted {
        /// The occurrence.
        occurrence: OccurrenceKey,
    },
    /// A component was created.
    ComponentAdded {
        /// The component.
        component: ComponentKey,
    },
    /// A component's name, properties, light bulbs or browser groups changed.
    ComponentChanged {
        /// The component.
        component: ComponentKey,
    },
    /// A component was deleted with its last occurrence.
    ComponentDeleted {
        /// The component.
        component: ComponentKey,
    },
    /// The edit target, the isolation, or an occurrence's grounding or selectability
    /// changed.
    AssemblyStateChanged,
    /// A parameter was created.
    ParameterAdded {
        /// The parameter.
        parameter: ParamKey,
        /// Its name.
        name: String,
    },
    /// A parameter's expression, value, name, comment or flag changed.
    ParameterChanged {
        /// The parameter.
        parameter: ParamKey,
    },
    /// A parameter was deleted.
    ParameterDeleted {
        /// The parameter's name at deletion.
        name: String,
    },
    /// The design type changed.
    DesignTypeChanged(DesignType),
    /// The design intent changed.
    DesignIntentChanged(DesignIntent),
    /// Modeling in an assembly design was toggled.
    ModelingInAssemblyChanged(bool),
    /// The design's units changed.
    UnitsChanged,
    /// The object-visibility filters, ground plane or light bulbs changed.
    DisplayChanged,
    /// A dependency between entries was recorded.
    DependencyAdded {
        /// The supplying entry.
        supplier: EntryKey,
        /// The consuming entry.
        consumer: EntryKey,
    },
    /// A recompute started.
    ComputeStarted,
    /// A timeline entry was computed.
    EntryComputed {
        /// The entry.
        entry: EntryKey,
        /// Its health after the compute.
        health: HealthState,
    },
    /// A recompute finished.
    ComputeFinished,
    /// A transaction was committed.
    TransactionCommitted {
        /// Its undo label.
        label: String,
    },
    /// A transaction was undone.
    Undone {
        /// Its undo label.
        label: String,
    },
    /// An undone transaction was redone.
    Redone {
        /// Its undo label.
        label: String,
    },
    /// The document was saved as a new version.
    DocumentSaved {
        /// The 1-based version in the file's history.
        version: usize,
    },
    /// The design was opened from a file.
    DocumentOpened,
}

/// A subscription handle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct SubscriptionId(u64);

type Handler = Box<dyn FnMut(&DesignEvent)>;

/// The notice a document sends before it writes a save: a handler may cancel the save
/// by setting [`DocumentSaving::is_operation_cancelled`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DocumentSaving {
    /// Whether the save writes a new file (save as).
    pub is_save_as: bool,
    /// Set by a handler to cancel the save; once set, later handlers see it set.
    pub is_operation_cancelled: bool,
}

type SavingHandler = Box<dyn FnMut(&mut DocumentSaving)>;

/// The subscribers of one design.
#[derive(Default)]
pub(crate) struct EventBus {
    next: u64,
    handlers: Vec<(SubscriptionId, Handler)>,
    saving: Vec<(SubscriptionId, SavingHandler)>,
}

impl fmt::Debug for EventBus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("EventBus")
            .field("subscribers", &self.handlers.len())
            .finish()
    }
}

impl EventBus {
    /// Adds a handler.
    pub fn subscribe(&mut self, handler: Handler) -> SubscriptionId {
        let id = SubscriptionId(self.next);
        self.next += 1;
        self.handlers.push((id, handler));
        id
    }

    /// Adds a handler of the saving notice.
    pub fn subscribe_saving(&mut self, handler: SavingHandler) -> SubscriptionId {
        let id = SubscriptionId(self.next);
        self.next += 1;
        self.saving.push((id, handler));
        id
    }

    /// Removes a handler of either kind; false when it was not subscribed.
    pub fn unsubscribe(&mut self, id: SubscriptionId) -> bool {
        let before = self.handlers.len() + self.saving.len();
        self.handlers.retain(|(h, _)| *h != id);
        self.saving.retain(|(h, _)| *h != id);
        self.handlers.len() + self.saving.len() != before
    }

    /// Sends the saving notice to every saving handler, in subscription order; true when
    /// a handler cancelled the save.
    pub fn saving(&mut self, is_save_as: bool) -> bool {
        let mut notice = DocumentSaving {
            is_save_as,
            is_operation_cancelled: false,
        };
        for (_, handler) in &mut self.saving {
            handler(&mut notice);
        }
        notice.is_operation_cancelled
    }

    /// Delivers events to every handler, in subscription order per event.
    pub fn deliver(&mut self, events: &[DesignEvent]) {
        for event in events {
            for (_, handler) in &mut self.handlers {
                handler(event);
            }
        }
    }
}
