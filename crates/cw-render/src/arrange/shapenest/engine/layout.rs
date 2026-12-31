//! Named slots of the engine memory, by byte offset.

use super::Ptr;

/// Set when a routine meets geometry it cannot handle; the run then stops placing.
pub(crate) const WARNING: Ptr = 0x22e190;
/// The run-time constants: π in double precision (+0), then π, π/2 and 2π in single
/// precision (+24, +28, +32), the coincident-point tolerance (+36) and the flattening
/// base length (+40).
pub(crate) const CONSTS: Ptr = 0x22e1c0;
/// Which sides of the free box the fit measures from (2 and 3: its high x side; 3 and 4:
/// its high y side).
pub(crate) const FIT_EDGE_MODE: Ptr = 0x12fb50;
/// Set when every fit rule scores box hugging alone.
pub(crate) const FIT_STRICT: Ptr = 0x22e188;
/// Set, with the strict fit, when a part may only touch the box sides it starts inside.
pub(crate) const FIT_TOUCH_ONLY: Ptr = 0x22e18c;
/// The sheet being filled (one-based).
pub(crate) const SHEET: Ptr = 0x12f918;
/// Parts placed so far on each sheet (`i32` by sheet, one-based from this offset plus 4).
pub(crate) const SHEET_PLACED: Ptr = 0x301b1c;
/// The sheet corner nesting starts from (1 to 4).
pub(crate) const START_CORNER: Ptr = 0x1acbc0;
