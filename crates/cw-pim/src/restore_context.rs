//! The state a tracking-text restore carries: whether operation ids written in the old
//! broken form are to be repaired, and whether one was found.

/// The context of restoring tracking data from text.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RestoreContext {
    need_repair_oper_id_on_load: bool,
    detected_bad_oper_id: bool,
}

impl RestoreContext {
    /// A context that repairs nothing and has found nothing.
    pub fn new() -> Self {
        Self::default()
    }

    /// Whether operation ids are repaired on load.
    pub fn need_repair_oper_id_on_load(&self) -> bool {
        self.need_repair_oper_id_on_load
    }

    /// Sets whether operation ids are repaired on load.
    pub fn set_need_repair_oper_id_on_load(&mut self, on: bool) {
        self.need_repair_oper_id_on_load = on;
    }

    /// Whether a broken operation id was found.
    pub fn detected_bad_oper_id(&self) -> bool {
        self.detected_bad_oper_id
    }

    /// Records whether a broken operation id was found.
    pub fn set_detected_bad_oper_id(&mut self, found: bool) {
        self.detected_bad_oper_id = found;
    }
}
