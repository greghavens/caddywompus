//! A record of the backend each batch actually ran on.
//!
//! Release checks must show which backend executed each eligible batch: a run that was meant
//! to be accelerated but executed on the CPU reference fails. Recording is off by default and
//! costs one atomic load per batch while off. [`start`] turns it on and clears the log,
//! [`take`] returns what was recorded and turns it off again.
//!
//! A batch is recorded once it has completed: a batch whose launch fails leaves no record,
//! because it did not run anywhere.

use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::backend::Backend;

/// One completed batch.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BatchRecord {
    /// The kernel (the [`Compute`](crate::Compute) method name, such as `gemm`).
    pub kernel: &'static str,
    /// The backend that executed it.
    pub backend: Backend,
}

static RECORDING: AtomicBool = AtomicBool::new(false);
static LOG: Mutex<Vec<BatchRecord>> = Mutex::new(Vec::new());

fn log() -> std::sync::MutexGuard<'static, Vec<BatchRecord>> {
    // A panic while the lock is held cannot leave the vector half-written (push is the only
    // mutation), so a poisoned lock is still usable.
    LOG.lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// Clears the log and starts recording.
pub fn start() {
    log().clear();
    RECORDING.store(true, Ordering::SeqCst);
}

/// Stops recording and returns every batch recorded since [`start`], in completion order.
pub fn take() -> Vec<BatchRecord> {
    RECORDING.store(false, Ordering::SeqCst);
    std::mem::take(&mut *log())
}

/// Whether recording is on.
pub fn is_recording() -> bool {
    RECORDING.load(Ordering::SeqCst)
}

/// Records a batch when it completed successfully; passes the result through.
pub(crate) fn batch<T, E>(
    kernel: &'static str,
    backend: Backend,
    result: Result<T, E>,
) -> Result<T, E> {
    if result.is_ok() && RECORDING.load(Ordering::SeqCst) {
        log().push(BatchRecord { kernel, backend });
    }
    result
}
