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
/// The placement search: best score (+0), its position (+4, +8), the part box (+28, four
/// values), the fit rule (+44), whether a position was found (+48), the outline range
/// searched (+52), the point aimed at (+104, +108) and its weight (+140).
pub(crate) const PICK: Ptr = 0x3076c0;
/// The filled region's outline points: x at this offset, `f32` by one-based point.
pub(crate) const REGION_X: Ptr = 0x32fb80;
/// The filled region's outline points: y at this offset, `f32` by one-based point.
pub(crate) const REGION_Y: Ptr = 0x369400;
/// The outline's point kinds (`i16` by one-based point).
pub(crate) const REGION_KIND: Ptr = 0x32fb80 + 0x1fff0;
/// The outlines' first points (`i16` by outline, read from `+0x2ffe6 + 2 * n`).
pub(crate) const REGION_START: Ptr = 0x32fb80 + 0x2ffe6;
/// The outline ranges searched (`i32` pairs from `+0x1ffec + 4 * n`).
pub(crate) const REGION_RANGE: Ptr = 0x369400 + 0x1ffec;
/// The hole being filled: its aim weight (+0), free box (+4, four values) and aim point
/// (+20, +24).
pub(crate) const HOLE: Ptr = 0x3683a0 + 0x810;
/// The sheets' free boxes (four `f32` by sheet, from sheet 1 at this offset).
pub(crate) const SHEET_FREE: Ptr = 0x301300 + 0x870;
/// The sheets' aim weights (`f32` by sheet).
pub(crate) const SHEET_AIM_WEIGHT: Ptr = 0x301300 + 0x858;
/// The sheets' aim points: x from this offset and y eight bytes on (`f32` by sheet).
pub(crate) const SHEET_AIM: Ptr = 0x301300 + 0x8e8;
