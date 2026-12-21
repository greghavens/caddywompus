//! Observation of the batch routing: how many evaluation batches actually took the
//! cw-compute routed path.

use std::sync::atomic::{AtomicU64, Ordering};

static ROUTED_BATCHES: AtomicU64 = AtomicU64::new(0);

/// Records one batch that took the cw-compute routed path. Called once per routed batch,
/// after its compute call has succeeded and before any output is written.
pub(crate) fn note_routed_batch() {
    ROUTED_BATCHES.fetch_add(1, Ordering::Relaxed);
}

/// Number of batches recorded by [`note_routed_batch`] since the process started: the routed
/// path ran at least this many times. A batch that fell through to the serial loop (an invalid
/// parameter or a compute error) is not recorded.
#[must_use]
pub fn routed_batch_count() -> u64 {
    ROUTED_BATCHES.load(Ordering::Relaxed)
}
