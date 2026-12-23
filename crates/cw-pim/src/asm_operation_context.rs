//! The process-wide state of the modelling operation being tracked: its operation type
//! and the switches of optimised ("new") tagging.
//!
//! All of it is shared by every thread, as in the original. The guard sets the optimised
//! switch for a scope and, when it ends, clears both that switch and the operation type.

use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};

static ENABLE_NEW_TAGGING: AtomicBool = AtomicBool::new(true);
static FORCE_ENABLE_NEW_TAGGING: AtomicBool = AtomicBool::new(false);
static OPTIMISED_TAGGING: AtomicBool = AtomicBool::new(false);
static PATTERN_TAG_OPTIMIZATION: AtomicBool = AtomicBool::new(false);
static CURRENT_OPERATION_TYPE: AtomicI32 = AtomicI32::new(0);

/// The process-wide operation context. It has no instances; every function is shared.
#[derive(Debug)]
pub struct ASMOperationContext;

impl ASMOperationContext {
    /// Sets the master switch of new tagging (on at start).
    pub fn enable_new_tagging(on: bool) {
        ENABLE_NEW_TAGGING.store(on, Ordering::SeqCst);
    }

    /// The master switch of new tagging.
    pub fn get_enable_new_tagging() -> bool {
        ENABLE_NEW_TAGGING.load(Ordering::SeqCst)
    }

    /// Sets the switch that forces new tagging (off at start).
    pub fn set_force_enable_new_tagging(on: bool) {
        FORCE_ENABLE_NEW_TAGGING.store(on, Ordering::SeqCst);
    }

    /// The switch that forces new tagging.
    pub fn force_enable_new_tagging() -> bool {
        FORCE_ENABLE_NEW_TAGGING.load(Ordering::SeqCst)
    }

    /// Sets whether the current operation tags optimised.
    pub fn set_optimised_tagging(on: bool) {
        OPTIMISED_TAGGING.store(on, Ordering::SeqCst);
    }

    /// Whether the current operation tags optimised.
    pub fn is_optimised_tagging() -> bool {
        OPTIMISED_TAGGING.load(Ordering::SeqCst)
    }

    /// Sets the pattern tag optimisation switch (off at start).
    pub fn set_enable_pattern_tag_optimization(on: bool) {
        PATTERN_TAG_OPTIMIZATION.store(on, Ordering::SeqCst);
    }

    /// The pattern tag optimisation switch.
    pub fn is_pattern_tag_optimization_enabled() -> bool {
        PATTERN_TAG_OPTIMIZATION.load(Ordering::SeqCst)
    }

    /// Sets the stored operation code of the current operation (0 at start: none).
    pub fn set_current_operation_type(code: i32) {
        CURRENT_OPERATION_TYPE.store(code, Ordering::SeqCst);
    }

    /// The stored operation code of the current operation.
    pub fn get_current_operation_type() -> i32 {
        CURRENT_OPERATION_TYPE.load(Ordering::SeqCst)
    }

    /// Whether the current operation has this stored code.
    pub fn is_current_operation(code: i32) -> bool {
        Self::get_current_operation_type() == code
    }
}

/// Sets the optimised-tagging switch for a scope; on drop it clears that switch and the
/// current operation type.
#[derive(Debug)]
pub struct ASMOperationContextGuard(());

impl ASMOperationContextGuard {
    /// Sets the optimised-tagging switch.
    pub fn new(optimised: bool) -> Self {
        ASMOperationContext::set_optimised_tagging(optimised);
        Self(())
    }
}

impl Drop for ASMOperationContextGuard {
    fn drop(&mut self) {
        ASMOperationContext::set_optimised_tagging(false);
        ASMOperationContext::set_current_operation_type(0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn switches_start_as_the_original_and_the_guard_resets() {
        assert!(ASMOperationContext::get_enable_new_tagging());
        assert!(!ASMOperationContext::force_enable_new_tagging());
        assert!(!ASMOperationContext::is_pattern_tag_optimization_enabled());
        {
            let _g = ASMOperationContextGuard::new(true);
            assert!(ASMOperationContext::is_optimised_tagging());
        }
        assert!(!ASMOperationContext::is_optimised_tagging());
        assert_eq!(ASMOperationContext::get_current_operation_type(), 0);
    }
}
