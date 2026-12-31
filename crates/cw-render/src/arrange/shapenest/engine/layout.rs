//! Named slots of the engine memory, by byte offset.

use super::Ptr;

/// Set when a routine meets geometry it cannot handle; the run then stops placing.
pub(crate) const WARNING: Ptr = 0x22e190;
/// Set when an outline being built runs past the point limit; the merge then stops.
pub(crate) const POINT_OVERFLOW: Ptr = WARNING + 4;
/// x and y (`f32`) of the closing run built to settle a turn between two outline runs.
pub(crate) const CLOSING_X: Ptr = 0x1102c0;
/// See [`CLOSING_X`].
pub(crate) const CLOSING_Y: Ptr = 0xf2e00;
/// Heights where the closing run crosses a vertical (`f32`).
pub(crate) const CLOSING_CROSSINGS: Ptr = 0xd5940;
/// Which way the last decided contour turn went (1 the least counterclockwise run,
/// 0 the most).
pub(crate) const LAST_TURN: Ptr = 0xd58f0;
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
/// The file unit of the paged quantity records.
pub(crate) const UNIT_COUNTS: Ptr = 0x12f900;
/// The file unit of the paged kit, plate and shape records.
pub(crate) const UNIT_ITEMS: Ptr = 0x12f910;
/// The open page of plates (2048 bytes; 24 plates a page).
pub(crate) const PLATES: Ptr = 0x303300;
/// The plate page's first record (+0), the record held (+4) and whether it changed (+8).
pub(crate) const PLATE_PAGE: Ptr = 0x303300 + 0x800;
/// The string pool's end offsets (`i32` by one-based string; string `i` ends where entry
/// `i` says and starts after entry `i - 1`).
pub(crate) const STRING_ENDS: Ptr = 0x398fc0;
/// The string pool's characters (one-based from this offset plus 1).
pub(crate) const STRING_POOL: Ptr = 0x398fc0 + 0x9fffe;
/// The parts counted so far while working out kit sets, kept between pages.
pub(crate) const KIT_PART_CURSOR: Ptr = 0x1be80;
/// The open page of kits: each kit's area (`f32` from +0), its first part (`i16` from
/// +0x7b0, the next kit's first part following it), sets wanted (`i16` from +0x798), the part shared with another
/// kit (`i16` from +0x7a4), the shared flag (`i8` from +0x7be), whether the page changed
/// (+0x808).
pub(crate) const KITS: Ptr = 0x29e700;
/// The open page of part quantities (1024 `i16`); the record held (+0x828), whether it
/// changed (+0x830) and the most pieces wanted of one part (+0x834).
pub(crate) const QTY_PAGE: Ptr = 0x29ef20;
/// The quantity pages' first records, by sheet (`i32`, sheet 1 four bytes on).
pub(crate) const QTY_PAGE_BASE: Ptr = 0x29ef20 + 0x7fc;
/// The open page of item parts (85 parts a page): each part's shape (`i16` from +0x750);
/// the page's first record (+0x800), the record held (+0x804), whether it changed (+0x808).
pub(crate) const PART_PAGE: Ptr = 0x367b80;
/// The open page of shapes (85 shapes a page, on the quantity file): each shape's first
/// point (`i32` from +0x6a4, the next shape's first point following it), the points
/// starting its mirrored lead (`i16` from +0x2a8) and tail (`i16` from +0x352), counted
/// from its first point; first record (+0x800), record held (+0x804), changed (+0x808).
pub(crate) const SHAPE_PAGE: Ptr = 0x368be0;
/// The open page of outline points (93 points a page): x (`f32` from +0), y (from +0x174),
/// the two direction components (from +0x2e8 and +0x45c), the step length (from +0x5d0)
/// and the point kind (`i16` from +0x744); first record (+0x800), record held (+0x808),
/// changed (+0x80c).
pub(crate) const POINT_PAGE: Ptr = 0xd6b3c0;
/// The current placement angle in degrees (`f64` at +0) and its cosine (+8) and sine (+16).
pub(crate) const ROTATION: Ptr = 0x38a520;
/// The run's torch offsets (`f32` from +0), how many torches cut at once (+0x104) and the
/// plate being filled (+0x10c).
pub(crate) const TORCHES: Ptr = 0x301c20;
/// The part being tried, loaded once for the clearance check: point count (`i32` at +4;
/// the placed part's count at +0), area (+8) and box (+16, four values). Its points are
/// at [`TRIED_X`], [`TRIED_Y`] and [`TRIED_KIND`], the placed part's after them.
pub(crate) const TRIED: Ptr = 0x568a0;
/// Merges run so far, wrapping past 63 (`i32`).
pub(crate) const MERGE_TICKS: Ptr = 0x568f0;
/// The tried part's x (`f32` by point).
pub(crate) const TRIED_X: Ptr = 0xdf7da4;
/// The tried part's y (`f32` by point).
pub(crate) const TRIED_Y: Ptr = 0xe13c58;
/// The tried part's point kinds (`i16` by point).
pub(crate) const TRIED_KIND: Ptr = 0xe91682;
/// Whether the shape overlap cache is valid (+0x20 and +0).
pub(crate) const OVERLAP_CACHE: Ptr = 0x976120;
/// When set, the clearance check measures the run's sheet size rather than the plate's
/// (`i32`; so does [`SHEET_SIZE_ONLY`] and more than one torch).
pub(crate) const RUN_SHEET_SIZE: Ptr = 0x1acc24;
/// See [`RUN_SHEET_SIZE`].
pub(crate) const SHEET_SIZE_ONLY: Ptr = 0x3032dc;
/// The nesting options (`i32`).
pub(crate) const NEST_OPTIONS: Ptr = 0x303b20;
/// The open page of plate use (1024 `i16`); whether it changed (+0x800).
pub(crate) const PLATE_USE: Ptr = 0x389d00;
/// Whether the next split-pair pick of the part being placed counts.
pub(crate) const PAIR_TOGGLE: Ptr = 0x1bf14;
/// Whether the next split-pair pick on the plate counts.
pub(crate) const PAIR_TOGGLE_PLATE: Ptr = 0x1bf10;
/// The open page of picks: the part picked (`i16` by one-based pick) and its pieces
/// (`i16` from +0x5a).
pub(crate) const PICKS: Ptr = 0x301300;
/// The region file's unit number.
pub(crate) const UNIT_REGIONS: Ptr = 0x12f900 + 0x220;
/// The region stores' header: by one-based store `b`, the shapes held (`i32` at
/// `4 * (b - 1)`), the points held (`+0xc + 4b`), the changed flags of the point window's
/// sub-pages (`+0x32c + 16b + 4k`), the window's page (`+0x37c + 4b`) and first point
/// (`+0x38c + 4b`), the first point record (`+0x39c + 4b`), the records between pages
/// (`+0x3ac + 4b`), the sub-pages of the window (`+0x3bc + 4b`), whether the shape page
/// changed (`+0x3cc + 4b`), the first shape record (`+0x3dc + 4b`) and the shape record
/// held (`+0x3ec + 4b`).
pub(crate) const REGION_HEAD: Ptr = 0x9761a0;
/// The region stores: each holds x (`f32` from +0), y (`f32` from +0x4000) and kind (`i16`
/// from +0x8000) of 4096 window points, then its shape page (two records from +0xa000).
pub(crate) const REGION_STORES: [Ptr; 4] = [0x369400, 0xa3eaa0, 0x32fb80, 0x9765a0];
/// Whether outlines are clipped to a grid (`i32`, from the sheet's clamp list).
pub(crate) const GRID_MODE: Ptr = 0x301260;
/// Which sides of the start corner a part keeps to (bit 0 the x side, bit 1 the y side;
/// bit 2 turns both off when only one torch cuts).
pub(crate) const CORNER_SIDES: Ptr = 0x1acbf4;
/// Set when placements must stay inside the limit box.
pub(crate) const LIMIT_ON: Ptr = 0x1acc6c;
/// The limit box: x high, y high, x low, y low (`f32` each).
pub(crate) const LIMIT_BOX: Ptr = 0x301300 + 0x8fc;
/// The part's turn while its outlines are clipped for the region (`f32` degrees).
pub(crate) const CLIP_TURN: Ptr = 0x3012cc;
/// The first record of the saved region stores, less one (`i32`), and the records between
/// saved pages (`i32` at +0x1c).
pub(crate) const SAVED_STORES: Ptr = 0x301d40;
/// The record buffer saved stores are read through (2048 bytes).
pub(crate) const SAVE_BUFFER: Ptr = 0x981680;
/// The merge scratch, over the record buffer: points (x and y `f32`, kind `i16`, 4000
/// each), the crossing heights, the runs of a traced contour (`i16`), the runs' first and
/// last points (`i16`) and the run count (`i32`).
pub(crate) const MERGE_X: Ptr = SAVE_BUFFER;
/// See [`MERGE_X`].
pub(crate) const MERGE_Y: Ptr = SAVE_BUFFER + 0x3e80;
/// See [`MERGE_X`].
pub(crate) const MERGE_KIND: Ptr = SAVE_BUFFER + 0x7d00;
/// See [`MERGE_X`].
pub(crate) const MERGE_CROSSINGS: Ptr = SAVE_BUFFER + 0x9c40;
/// See [`MERGE_X`].
pub(crate) const MERGE_CONTOUR: Ptr = SAVE_BUFFER + 0x445c0;
/// See [`MERGE_X`].
pub(crate) const MERGE_STARTS: Ptr = SAVE_BUFFER + 0x704e0;
/// See [`MERGE_X`].
pub(crate) const MERGE_ENDS: Ptr = SAVE_BUFFER + 0x7ef40;
/// See [`MERGE_X`].
pub(crate) const MERGE_RUNS: Ptr = SAVE_BUFFER + 0x8d9a4;
/// The crossings found between two shapes being merged, over the same scratch: x and
/// y (`f32`), then the step crossed, the outline point found from and the owner (`i16`
/// each), and their count (`i32`).
pub(crate) const MERGE_CROSS_X: Ptr = MERGE_CROSSINGS;
/// See [`MERGE_CROSS_X`].
pub(crate) const MERGE_CROSS_Y: Ptr = SAVE_BUFFER + 0x27100;
/// See [`MERGE_CROSS_X`].
pub(crate) const MERGE_CROSS_STEP: Ptr = MERGE_CONTOUR;
/// See [`MERGE_CROSS_X`].
pub(crate) const MERGE_CROSS_FROM: Ptr = SAVE_BUFFER + 0x53020;
/// See [`MERGE_CROSS_X`].
pub(crate) const MERGE_CROSS_OWNER: Ptr = SAVE_BUFFER + 0x61a80;
/// See [`MERGE_CROSS_X`].
pub(crate) const MERGE_CROSS_COUNT: Ptr = SAVE_BUFFER + 0x8d9a0;
/// The saved-stream file's next free record (`i32`).
pub(crate) const SAVE_NEXT: Ptr = 0xa0f850;
/// The string pool's strings in sorted order (one-based string numbers, `i32`).
pub(crate) const STRING_ORDER: Ptr = STRING_ENDS + 0x50000;
/// The strings in the pool (`i32`), then the characters used (`i32` at +4).
pub(crate) const STRING_COUNT: Ptr = STRING_ENDS + 0x140000;
/// The open record of the plate outline saves: names (20 characters each, from +0),
/// turns (`f32` from +0x4ec), first records (`i32` from +0x5e8), mirror flags (`i16` from
/// +0x6e4) and records taken (`i16` from +0x762), each by entry; then the entries on the
/// record (+0x7e0), the next record of the chain (+0x7e4), the record held (+0x7e8),
/// whether it changed (+0x7ec) and the region file's next free record (+0x7f0).
pub(crate) const OUTLINE_SAVES: Ptr = 0x389500;
/// The character added to saved outline names (`i32`; none when not positive).
pub(crate) const NAME_MARK: Ptr = 0x303fa0;
/// The part save stream: its record buffer (2048 bytes), then the record held (+0x800),
/// whether it changed (+0x804), the byte position (+0x808), the position and record the
/// next save starts from (+0x80c, +0x810) and whether the stream must start afresh
/// (+0x814).
pub(crate) const PART_STREAM: Ptr = 0xa3da20;
/// Where each saved part starts in the part save stream: the record (`i32` by part from
/// +0x674) and the byte position plus one (`i16` by part from +0x78a); +0x818 is set once
/// anything was saved.
pub(crate) const PART_SAVES: Ptr = 0xa3e240;
/// The first point of the next shape page while a saved part is loaded (`i32`, kept
/// between calls).
pub(crate) const LOAD_NEXT_FIRST: Ptr = 0x12d780;
/// The open record of the saved part names, sorted, 78 a record: names (20 characters
/// from +0), each name's turn list record (`i32` from +0x614) and its entries (`i16` from
/// +0x756), by one-based entry; then the next and previous records of the chain (+0x750,
/// +0x754), the record held (+0x800), whether it changed (+0x804), the names saved
/// (+0x808), the held record's place in the chain (+0x80c), the saved-stream file's next
/// free record (+0x810) and its unit (+0x814).
pub(crate) const PART_NAMES: Ptr = 0xa0f040;
/// The sweep under way: the corner direction turned by the sweep angle (x at +0, y at +8,
/// `f32`, two for an arc), the swept step's offsets turned (x at +16, y at +28, `f32`,
/// three for an arc) and the kind of step swept (+40, `i32`: 2 a line, 3 an arc).
pub(crate) const SWEEP: Ptr = 0xd6bbe0;
/// Which of the two lists of nests is being filled (`i32`, 1 or 2).
pub(crate) const NEST_LIST: Ptr = 0x12f914;
/// The records the nest file has been written up to (`i32`).
pub(crate) const NEST_RECORDS: Ptr = 0x12fb1c;
/// The unit of the current sheet's saved outlines (`i32`).
pub(crate) const UNIT_OUTLINES: Ptr = 0x12fb24;
/// Set when offcuts are tried from both corners (`i32`).
pub(crate) const OFFCUT_CORNERS: Ptr = 0x12fb28;
/// The stack options packed in one number (`i32`).
pub(crate) const STACK_OPTIONS: Ptr = 0x12fb54;
/// Set when an offcut is nested where it was cut (`i32`).
pub(crate) const OFFCUT_IN_PLACE: Ptr = 0x12fb5c;
/// The run's cutting options as one number of bits (`i32`; 8 one torch only, 4 pairs,
/// 2 a check per torch).
pub(crate) const CUT_OPTIONS: Ptr = 0x1acc00;
/// Set when no mirrored pass is made (`i32`).
pub(crate) const ONE_PASS: Ptr = 0x22df48;
/// The orders: names (`i32` from +0), pieces wanted (`i16` from +4000) and left by list and
/// side (four `i16` an order from +5998 + 2 a list or side), sheets started on (from
/// +13998, the same way), whether each is closed (`i32` from +22000), their number
/// (+26000), the pick that broke an order (+26004) and its record (+26008), pieces placed
/// by side (two `i16` an order from +26010) and whether an order was finished (+30012).
pub(crate) const ORDERS: Ptr = 0x2f9cc0;
/// The split pair under way: whether there is one (+0), its place in the sequence (+4), its
/// name (+8) and the totals of the sheet before its first half (+12 to +60).
pub(crate) const SPLIT: Ptr = 0x307680;
/// The open page of holes to fill: the sheet pick (`i16` from +0), the hole's shape
/// (`i16` from +682) and the place in the sequence (`i16` from +1364), 341 a page; the
/// first record (+2048), the holes waiting (+2052), the record held (+2056) and whether it
/// changed (+2060). The hole being filled follows ([`HOLE`]).
pub(crate) const HOLES: Ptr = 0x3683a0;
/// The sequences: the kits in each (`i32` from -4 + 4 a sequence), each one's first record
/// (`i32` from +20 + 4 a sequence), whether the page changed (+48), the record held (+60)
/// and the sequence it is of (+72).
pub(crate) const SEQUENCES: Ptr = 0x389420;
/// The open page of a sequence, 113 kits: the kit (`i16`, negative for a kit's share), the
/// rotations allowed (`i16` from +226), the first and last angle (`f32` pairs from +904)
/// and the priority (`i16` from +1808).
pub(crate) const SEQUENCE_PAGE: Ptr = 0xd6bc20;
/// Free offcut numbers: used number (`i16` by range), the range in use (+516) and the
/// ranges (+512).
pub(crate) const OFFCUT_NUMBERS: Ptr = 0xa146a0;
/// The sheet choices of a filled gang: whether every sheet is taken (+8), or as many as
/// asked for (+12).
pub(crate) const GANG: Ptr = 0x302860;
/// The switch that filters kits by the width in their name (`i32`, on at -1).
pub(crate) const WIDTH_FILTER: Ptr = 0x301244;
/// The run's progress: the sheet area (+4), the best use so far (+16).
pub(crate) const PROGRESS: Ptr = 0x301d80;
/// The pair of parts last swept against each other (`i32` or `f32` words): the second
/// part's kit (+0), its first and last item (+4, +8), the item and shape last read of it
/// (+0x30, and +0x10 to +0x1c its shape's first point, lead, tail and last point) and the
/// contours read (+0x20); the same of the first part (+0xc its item, +0x4c its shape,
/// +0x34 to +0x40, +0x44), which part it was (+0x24), its items (+0x28, +0x2c) and what
/// it is (+0x48); then both parts' turns (+0x50, +0x54) and places (+0x58, +0x5c, +0x60,
/// +0x64), point counts (+0x68, +0x6c) and mirror flags (+0x70, +0x74).
pub(crate) const LAST_PAIR: Ptr = 0x976120;
/// The first part's points, loaded to be swept: x, y, step directions, step lengths (`f32`
/// each) and kinds (`i16`).
pub(crate) const FIXED_POINTS: [Ptr; 6] =
    [0xd6c420, 0xd882d4, 0xda4188, 0xdc003c, 0xddbef0, 0xe83728];
/// The second part's points: as [`FIXED_POINTS`].
pub(crate) const MOVING_POINTS: [Ptr; 6] =
    [TRIED_X, TRIED_Y, 0xe2fb0c, 0xe4b9c0, 0xe67874, TRIED_KIND];
/// Whether the second part is swept by its box alone (`i32`; never set).
pub(crate) const BY_BOX: Ptr = 0xd58c0;
/// What the union of a sheet's picks last placed (`i32` or `f32` words): the torch
/// spacing (+0), torch count (+4), mirror flag (+8), then the second part's kit (+12),
/// name (+16) and side (+20), the part (+24), the second part's turn (+28), then where
/// the part stood (y +32, x +36, turn +40).
pub(crate) const UNION_LAST: Ptr = 0x1bee0;
/// What the last pick added on its own: y (+0), x (+4), the sides asked for (+8), the
/// second part's turn (+12), the part's turn (+16) and the part (+20).
pub(crate) const ADDED_LAST: Ptr = 0x1bec0;
/// Whether [`ADDED_LAST`] may be used again (+0) and its mirror flag (+4), `i32` each.
pub(crate) const ADDED_AGAIN: Ptr = 0x20;
