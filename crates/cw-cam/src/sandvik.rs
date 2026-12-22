//! The Sandvik Coromant integration hooks (`SandvikIntegration`): user settings, the stock
//! material of a setup, and the two events the setup and operation dialogs fire.
//!
//! The pre-integration event fires just before a setup or operation dialog opens; its
//! handlers switch on the integration buttons through five flags that the dialog reads after
//! every handler has returned. The integration event fires when one of the buttons is
//! pressed, with the button's action string.
//!
//! Handlers are kept in subscription order. Adding never checks for duplicates and always
//! succeeds; removing always succeeds and drops every entry of that handler. A firing calls
//! each distinct handler once, in the order of its first subscription.

use std::cell::RefCell;
use std::rc::Rc;

use crate::document::{CamDocument, ObjectId, ObjectKind};
use crate::error::{CamError, CamResult};

/// Action of the select-assembly button.
pub const ACTION_SELECT_ASSEMBLY: &str = "selectAssembly";
/// Action of the edit-assembly button.
pub const ACTION_EDIT_ASSEMBLY: &str = "editAssembly";
/// Action of the tool-recommendation button.
pub const ACTION_GET_TOOL_RECOMMENDATION: &str = "getToolRecommendation";
/// Action of the cutting-data button.
pub const ACTION_GET_CUTTING_DATA: &str = "getCuttingData";
/// Action of the set-material button.
pub const ACTION_SET_MATERIAL: &str = "setMaterial";

/// The dialog parameters the integration sets up after the pre-integration event.
pub const INTEGRATION_PARAMETERS: [&str; 6] = [
    "sandvik_select_assembly",
    "sandvik_edit_assembly",
    "sandvik_get_tool_recommendation",
    "sandvik_get_cutting_data",
    "sandvik_set_material",
    "sandvik_material_text_proxy",
];

/// Arguments of the pre-integration event (`SandvikPreIntegrationEventArgs`). Every flag
/// starts false.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PreIntegrationEventArgs {
    /// The setup or operation whose dialog is opening.
    pub context_object: Option<ObjectId>,
    /// Show the material button of the setup dialog.
    pub show_set_material: bool,
    /// Show the select-assembly button.
    pub show_select_tool_assembly: bool,
    /// Show the edit-assembly button.
    pub show_edit_tool_assembly: bool,
    /// Show the tool-recommendation button.
    pub show_get_tool_recommendation: bool,
    /// Show the cutting-data button.
    pub show_get_cutting_data: bool,
}

/// Arguments of the integration event (`SandvikIntegrationEventArgs`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IntegrationEventArgs {
    /// The pressed button's action (see the `ACTION_*` constants).
    pub action: String,
    /// The setup or operation of the dialog.
    pub context_object: Option<ObjectId>,
}

/// A handler of an event with arguments `A`. Handlers are compared by identity.
pub type Handler<A> = Rc<dyn Fn(&mut A)>;

/// An event: its handlers in subscription order.
pub struct Event<A> {
    handlers: RefCell<Vec<Handler<A>>>,
}

impl<A> Default for Event<A> {
    fn default() -> Self {
        Event {
            handlers: RefCell::new(Vec::new()),
        }
    }
}

impl<A> std::fmt::Debug for Event<A> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Event")
            .field("handlers", &self.handlers.borrow().len())
            .finish()
    }
}

impl<A> Event<A> {
    /// Subscribes a handler at the end; a handler added twice is kept twice. Always true.
    pub fn add(&self, handler: &Handler<A>) -> bool {
        self.handlers.borrow_mut().push(Rc::clone(handler));
        true
    }

    /// Removes every subscription of the handler. Always true, also for a handler never
    /// added.
    pub fn remove(&self, handler: &Handler<A>) -> bool {
        self.handlers
            .borrow_mut()
            .retain(|h| !Rc::ptr_eq(h, handler));
        true
    }

    /// The number of subscriptions (duplicates counted).
    #[must_use]
    pub fn subscription_count(&self) -> usize {
        self.handlers.borrow().len()
    }

    /// Calls each distinct handler once, in the order of its first subscription.
    pub fn fire(&self, args: &mut A) {
        let handlers = self.handlers.borrow().clone();
        let mut called: Vec<&Handler<A>> = Vec::with_capacity(handlers.len());
        for h in &handlers {
            if called.iter().any(|c| Rc::ptr_eq(c, h)) {
                continue;
            }
            called.push(h);
            h(args);
        }
    }
}

/// The Sandvik integration (`SandvikIntegration`). [`SandvikIntegration::get`] returns the
/// one process-wide instance.
#[derive(Debug, Default)]
pub struct SandvikIntegration {
    settings: RefCell<String>,
    /// Fires before a setup or operation dialog opens (`preIntegrationEvent`).
    pub pre_integration_event: Event<PreIntegrationEventArgs>,
    /// Fires when an integration button is pressed (`integrationEvent`).
    pub integration_event: Event<IntegrationEventArgs>,
}

thread_local! {
    static INSTANCE: Rc<SandvikIntegration> = Rc::new(SandvikIntegration::default());
}

fn setup_object(doc: &CamDocument, setup: Option<ObjectId>) -> CamResult<ObjectId> {
    let id = setup.ok_or_else(|| CamError::bad_call("a setup is required"))?;
    match doc.object(id)?.kind {
        ObjectKind::Setup(_) => Ok(id),
        _ => Err(CamError::bad_call("the object is not a setup")),
    }
}

impl SandvikIntegration {
    /// The process-wide instance (`get`).
    #[must_use]
    pub fn get() -> Rc<SandvikIntegration> {
        INSTANCE.with(Rc::clone)
    }

    /// The user's integration settings (`settings`): a user preference, not part of any
    /// document. Empty until set.
    #[must_use]
    pub fn settings(&self) -> String {
        self.settings.borrow().clone()
    }

    /// Stores the user's integration settings. Any string is accepted; always true.
    pub fn set_settings(&self, value: &str) -> bool {
        value.clone_into(&mut self.settings.borrow_mut());
        true
    }

    /// The stock material id of a setup (`getStockMaterialId`), `""` when none was set.
    ///
    /// # Errors
    /// Code 3 for a missing setup or an object that is not a setup.
    pub fn stock_material_id(
        &self,
        doc: &CamDocument,
        setup: Option<ObjectId>,
    ) -> CamResult<String> {
        let id = setup_object(doc, setup)?;
        Ok(doc
            .object(id)?
            .sandvik_material_id
            .clone()
            .unwrap_or_default())
    }

    /// Sets the stock material id of a setup (`setStockMaterialId`); true on success.
    ///
    /// # Errors
    /// Code 3 for a missing setup, a missing value or an object that is not a setup.
    pub fn set_stock_material_id(
        &self,
        doc: &mut CamDocument,
        setup: Option<ObjectId>,
        id: Option<&str>,
    ) -> CamResult<bool> {
        let s = setup_object(doc, setup)?;
        let id = id.ok_or_else(|| CamError::bad_call("a material id is required"))?;
        doc.object_mut(s)?.sandvik_material_id = Some(id.to_string());
        Ok(true)
    }

    /// The stock material text a setup shows (`getStockMaterialText`), `""` when none was
    /// set.
    ///
    /// # Errors
    /// Code 3 for a missing setup or an object that is not a setup.
    pub fn stock_material_text(
        &self,
        doc: &CamDocument,
        setup: Option<ObjectId>,
    ) -> CamResult<String> {
        let id = setup_object(doc, setup)?;
        Ok(doc
            .object(id)?
            .sandvik_material_text
            .clone()
            .unwrap_or_default())
    }

    /// Sets the stock material text a setup shows (`setStockMaterialText`); true on success.
    ///
    /// # Errors
    /// Code 3 for a missing setup, a missing value or an object that is not a setup.
    pub fn set_stock_material_text(
        &self,
        doc: &mut CamDocument,
        setup: Option<ObjectId>,
        text: Option<&str>,
    ) -> CamResult<bool> {
        let s = setup_object(doc, setup)?;
        let text = text.ok_or_else(|| CamError::bad_call("a material text is required"))?;
        doc.object_mut(s)?.sandvik_material_text = Some(text.to_string());
        Ok(true)
    }

    /// Fires the pre-integration event for a dialog about to open and returns the flags the
    /// handlers left.
    #[must_use]
    pub fn fire_pre_integration(&self, context: Option<ObjectId>) -> PreIntegrationEventArgs {
        let mut args = PreIntegrationEventArgs {
            context_object: context,
            ..PreIntegrationEventArgs::default()
        };
        self.pre_integration_event.fire(&mut args);
        args
    }

    /// Fires the integration event for a pressed button.
    pub fn fire_integration(&self, action: &str, context: Option<ObjectId>) {
        let mut args = IntegrationEventArgs {
            action: action.to_string(),
            context_object: context,
        };
        self.integration_event.fire(&mut args);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::OperationTypes;
    use crate::error::ErrorCode;

    #[test]
    fn get_returns_one_instance_with_user_settings() {
        let a = SandvikIntegration::get();
        let b = SandvikIntegration::get();
        assert!(Rc::ptr_eq(&a, &b));
        assert!(a.set_settings("{\"user\": 1}"));
        assert_eq!(b.settings(), "{\"user\": 1}");
        assert!(a.set_settings(""));
        assert_eq!(b.settings(), "");
    }

    #[test]
    fn stock_material_lives_on_the_setup() {
        let mut doc = CamDocument::new();
        let input = doc.create_setup_input(OperationTypes::MillingOperation);
        let setup = doc.add_setup(input).unwrap();
        let folder = doc.add_folder(setup, "f").unwrap();
        let s = SandvikIntegration::default();
        assert_eq!(s.stock_material_id(&doc, Some(setup)).unwrap(), "");
        assert_eq!(s.stock_material_text(&doc, Some(setup)).unwrap(), "");
        assert!(
            s.set_stock_material_id(&mut doc, Some(setup), Some("P1.2"))
                .unwrap()
        );
        assert!(
            s.set_stock_material_text(&mut doc, Some(setup), Some("Steel"))
                .unwrap()
        );
        assert_eq!(s.stock_material_id(&doc, Some(setup)).unwrap(), "P1.2");
        assert_eq!(s.stock_material_text(&doc, Some(setup)).unwrap(), "Steel");
        for err in [
            s.stock_material_id(&doc, None).unwrap_err(),
            s.stock_material_text(&doc, Some(folder)).unwrap_err(),
            s.set_stock_material_id(&mut doc, None, Some("x"))
                .unwrap_err(),
            s.set_stock_material_id(&mut doc, Some(setup), None)
                .unwrap_err(),
            s.set_stock_material_text(&mut doc, Some(folder), Some("x"))
                .unwrap_err(),
            s.set_stock_material_text(&mut doc, Some(setup), None)
                .unwrap_err(),
        ] {
            assert_eq!(err.code, ErrorCode::BadApiCall);
        }
        assert_eq!(s.stock_material_id(&doc, Some(setup)).unwrap(), "P1.2");
    }

    #[test]
    fn handlers_run_once_each_in_subscription_order() {
        let s = SandvikIntegration::default();
        let log = Rc::new(RefCell::new(Vec::new()));
        let l1 = Rc::clone(&log);
        let first: Handler<PreIntegrationEventArgs> = Rc::new(move |a| {
            l1.borrow_mut().push(1);
            a.show_set_material = true;
        });
        let l2 = Rc::clone(&log);
        let second: Handler<PreIntegrationEventArgs> = Rc::new(move |a| {
            l2.borrow_mut().push(2);
            a.show_get_cutting_data = a.show_set_material;
        });
        assert!(s.pre_integration_event.add(&first));
        assert!(s.pre_integration_event.add(&second));
        assert!(s.pre_integration_event.add(&first));
        assert_eq!(s.pre_integration_event.subscription_count(), 3);
        let flags = s.fire_pre_integration(Some(7));
        assert_eq!(*log.borrow(), vec![1, 2]);
        assert_eq!(flags.context_object, Some(7));
        assert!(flags.show_set_material && flags.show_get_cutting_data);
        assert!(!flags.show_select_tool_assembly && !flags.show_edit_tool_assembly);
        assert!(!flags.show_get_tool_recommendation);
        // Removing drops every entry; removing an unknown handler still succeeds.
        assert!(s.pre_integration_event.remove(&first));
        assert!(s.pre_integration_event.remove(&first));
        assert_eq!(s.pre_integration_event.subscription_count(), 1);
        log.borrow_mut().clear();
        let flags = s.fire_pre_integration(None);
        assert_eq!(*log.borrow(), vec![2]);
        assert!(!flags.show_set_material);
    }

    #[test]
    fn integration_event_carries_the_action() {
        let s = SandvikIntegration::default();
        let seen = Rc::new(RefCell::new(Vec::new()));
        let sink = Rc::clone(&seen);
        let h: Handler<IntegrationEventArgs> =
            Rc::new(move |a| sink.borrow_mut().push((a.action.clone(), a.context_object)));
        s.integration_event.add(&h);
        s.fire_integration(ACTION_EDIT_ASSEMBLY, Some(3));
        s.fire_integration(ACTION_SET_MATERIAL, None);
        assert_eq!(
            *seen.borrow(),
            vec![
                ("editAssembly".to_string(), Some(3)),
                ("setMaterial".to_string(), None)
            ]
        );
    }
}
