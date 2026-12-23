//! The process-wide callback that decides whether naming tags travel when the kernel
//! copies their owner. With no callback registered they always do.

use std::sync::{Arc, Mutex};

use crate::topology::EntityId;

/// Decides whether an attribute is copied with its owner.
pub trait AsmCopyAttribCb: Send + Sync {
    /// Sets `copy` to whether the attribute on `owner` is copied. The answer says whether
    /// the callback handled the question.
    fn copy_attrib_with_owner(&self, owner: Option<EntityId>, copy: &mut bool) -> bool;
}

/// The plain callback: every attribute is copied.
#[derive(Clone, Copy, Debug, Default)]
pub struct AsmCopyAttribCbDefault;

impl AsmCopyAttribCb for AsmCopyAttribCbDefault {
    fn copy_attrib_with_owner(&self, _owner: Option<EntityId>, copy: &mut bool) -> bool {
        *copy = true;
        true
    }
}

static CALLBACK: Mutex<Option<Arc<dyn AsmCopyAttribCb>>> = Mutex::new(None);

fn slot() -> std::sync::MutexGuard<'static, Option<Arc<dyn AsmCopyAttribCb>>> {
    CALLBACK.lock().unwrap_or_else(|e| e.into_inner())
}

/// Installs `cb` in place of any callback before it.
pub fn register_callback(cb: Arc<dyn AsmCopyAttribCb>) -> bool {
    *slot() = Some(cb);
    true
}

/// Removes the installed callback, whichever it is. The answer says whether it was `cb`.
pub fn unregister_callback(cb: &Arc<dyn AsmCopyAttribCb>) -> bool {
    let mut s = slot();
    let was = s
        .as_ref()
        .is_some_and(|cur| std::ptr::addr_eq(Arc::as_ptr(cur), Arc::as_ptr(cb)));
    *s = None;
    was
}

/// The installed callback.
pub fn callback() -> Option<Arc<dyn AsmCopyAttribCb>> {
    slot().clone()
}

/// Whether a naming tag is copied with its owner: `true` without a callback, otherwise
/// what the callback sets, starting from `true`, for an unnamed owner.
pub fn naming_tag_copyable() -> bool {
    match callback() {
        None => true,
        Some(cb) => {
            let mut copy = true;
            cb.copy_attrib_with_owner(None, &mut copy);
            copy
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Refuse;

    impl AsmCopyAttribCb for Refuse {
        fn copy_attrib_with_owner(&self, owner: Option<EntityId>, copy: &mut bool) -> bool {
            assert_eq!(owner, None);
            assert!(*copy);
            *copy = false;
            true
        }
    }

    /// One test owns the process-wide slot so no other test sees it change.
    #[test]
    fn the_callback_decides_and_unregistering_always_clears() {
        assert!(naming_tag_copyable());
        let refuse: Arc<dyn AsmCopyAttribCb> = Arc::new(Refuse);
        assert!(register_callback(refuse.clone()));
        assert!(!naming_tag_copyable());
        let other: Arc<dyn AsmCopyAttribCb> = Arc::new(AsmCopyAttribCbDefault);
        assert!(!unregister_callback(&other));
        assert!(callback().is_none());
        assert!(naming_tag_copyable());
        assert!(register_callback(other.clone()));
        assert!(naming_tag_copyable());
        assert!(unregister_callback(&other));
        assert!(callback().is_none());
    }
}
