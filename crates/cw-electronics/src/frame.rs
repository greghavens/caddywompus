//! Drawing frames (§13.4) and the frame cell grid that gives nets, instances and
//! elements their column and row.
//!
//! A frame is a rectangle with a signed column count (−127..127, numbers; negative
//! counts number from the right), a signed row count (−26..26, letters from the
//! top; negative counts letter from the bottom) and a border mask (1 bottom, 2
//! right, 4 top, 8 left). Corners are stored normalised.
//!
//! The cell grid covers the frame minus a border strip of [`FRAME_BORDER_U`] on
//! each side whose bit is set. Cell sizes are the inner size divided by the count,
//! truncated; a zero count, or an inner size smaller than the count, gives cell
//! size 0. A point left of (above) the inner area is in column 1 (row 1), right of
//! (below) it in the last column (row); otherwise the cell is counted from the
//! inner left (top) edge, a point on an interior boundary taking the cell to its
//! right (below). The truncation band and the far edge give `count + 1`. With a
//! negative count the index is mirrored to `|count| + 1 − index`. Index 0 reads
//! `?`; columns print as decimal numbers, rows as the character `64 + row`.

use crate::board::Board;
use crate::error::EcadError;
use crate::ids::{ElementId, FrameId, InstanceId, ModuleInstanceId, NetId, SheetId};
use crate::layers::Layers;
use crate::net::SegmentOwner;
use crate::schematic::{Schematic, rotate_mirror};
use crate::units::EcadPoint2D;
use crate::units::coord_ok;

/// Width of a frame's border strip, 150 mil.
pub const FRAME_BORDER_U: i32 = 1_219_200;

/// Default column count of `Frames.addByTwoPoints`.
pub const DEFAULT_FRAME_COLUMNS: i32 = 8;
/// Default row count of `Frames.addByTwoPoints`.
pub const DEFAULT_FRAME_ROWS: i32 = 5;
/// Default border mask of `Frames.addByTwoPoints` (all four sides).
pub const DEFAULT_FRAME_BORDER: u8 = 15;

/// Border bit: bottom side.
pub const BORDER_BOTTOM: u8 = 1;
/// Border bit: right side.
pub const BORDER_RIGHT: u8 = 2;
/// Border bit: top side.
pub const BORDER_TOP: u8 = 4;
/// Border bit: left side.
pub const BORDER_LEFT: u8 = 8;

/// A frame: corners (normalised), column and row counts, border mask and layer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    pub(crate) id: FrameId,
    pub(crate) x1: i32,
    pub(crate) y1: i32,
    pub(crate) x2: i32,
    pub(crate) y2: i32,
    pub(crate) columns: i32,
    pub(crate) rows: i32,
    pub(crate) border: u8,
    pub(crate) layer: usize,
    pub(crate) locked: bool,
}

impl Frame {
    /// A frame through two corners, stored normalised.
    #[must_use]
    pub fn new(
        c1: EcadPoint2D,
        c2: EcadPoint2D,
        layer: usize,
        columns: i32,
        rows: i32,
        border: u8,
    ) -> Self {
        Self {
            id: FrameId::fresh(),
            x1: c1.x().min(c2.x()),
            y1: c1.y().min(c2.y()),
            x2: c1.x().max(c2.x()),
            y2: c1.y().max(c2.y()),
            columns,
            rows,
            border,
            layer,
            locked: false,
        }
    }

    /// The frame's id.
    #[must_use]
    pub fn id(&self) -> FrameId {
        self.id
    }

    /// Lower-left corner.
    #[must_use]
    pub fn lower_left(&self) -> EcadPoint2D {
        EcadPoint2D::create(self.x1, self.y1)
    }

    /// Upper-right corner.
    #[must_use]
    pub fn upper_right(&self) -> EcadPoint2D {
        EcadPoint2D::create(self.x2, self.y2)
    }

    /// Signed column count.
    #[must_use]
    pub fn columns(&self) -> i32 {
        self.columns
    }

    /// Signed row count.
    #[must_use]
    pub fn rows(&self) -> i32 {
        self.rows
    }

    /// Border mask.
    #[must_use]
    pub fn border(&self) -> u8 {
        self.border
    }

    /// Layer number.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }

    /// Whether the frame is locked.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }

    /// The inner area the cell grid covers: `(left, bottom, right, top)`.
    #[must_use]
    pub fn inner(&self) -> (i64, i64, i64, i64) {
        let (x1, x2) = (
            i64::from(self.x1.min(self.x2)),
            i64::from(self.x1.max(self.x2)),
        );
        let (y1, y2) = (
            i64::from(self.y1.min(self.y2)),
            i64::from(self.y1.max(self.y2)),
        );
        let b = i64::from(FRAME_BORDER_U);
        let strip = |bit: u8| if self.border & bit != 0 { b } else { 0 };
        (
            x1 + strip(BORDER_LEFT),
            y1 + strip(BORDER_BOTTOM),
            x2 - strip(BORDER_RIGHT),
            y2 - strip(BORDER_TOP),
        )
    }

    /// The column index of x (0 = unknown; see the module documentation).
    #[must_use]
    pub fn column_index(&self, x: i32) -> i32 {
        let (left, _, right, _) = self.inner();
        let n = i64::from(self.columns.unsigned_abs());
        let x = i64::from(x);
        let idx = if x < left {
            1
        } else if x > right {
            n
        } else {
            let size = cell_size(right - left, n);
            if size == 0 { 0 } else { (x - left) / size + 1 }
        };
        mirror_index(idx, self.columns)
    }

    /// The row index of y, counted from the top (0 = unknown).
    #[must_use]
    pub fn row_index(&self, y: i32) -> i32 {
        let (_, bottom, _, top) = self.inner();
        let n = i64::from(self.rows.unsigned_abs());
        let y = i64::from(y);
        let idx = if y > top {
            1
        } else if y < bottom {
            n
        } else {
            let size = cell_size(top - bottom, n);
            if size == 0 { 0 } else { (top - y) / size + 1 }
        };
        mirror_index(idx, self.rows)
    }

    /// The column label of point `p`.
    #[must_use]
    pub fn column_label(&self, p: EcadPoint2D) -> String {
        column_label(self.column_index(p.x()))
    }

    /// The row label of point `p`.
    #[must_use]
    pub fn row_label(&self, p: EcadPoint2D) -> String {
        row_label(self.row_index(p.y()))
    }
}

fn cell_size(extent: i64, count: i64) -> i64 {
    if count == 0 || extent < count {
        0
    } else {
        extent / count
    }
}

fn mirror_index(idx: i64, count: i32) -> i32 {
    let idx = if count < 0 {
        i64::from(count.unsigned_abs()) + 1 - idx
    } else {
        idx
    };
    i32::try_from(idx).unwrap_or(0)
}

/// A column index as text: `?` for 0, otherwise the decimal number.
#[must_use]
pub fn column_label(index: i32) -> String {
    if index == 0 {
        "?".to_owned()
    } else {
        index.to_string()
    }
}

/// A row index as text: `?` for 0, otherwise the character with code `64 + index`.
#[must_use]
pub fn row_label(index: i32) -> String {
    if index == 0 {
        return "?".to_owned();
    }
    u32::try_from(64 + index)
        .ok()
        .and_then(char::from_u32)
        .map_or_else(|| "?".to_owned(), |c| c.to_string())
}

/// The two-token range of the points `left` and `right` in `frame`:
/// `(columnRange, rowRange)`; `("? ?", "? ?")` without a frame.
#[must_use]
pub fn range_strings(
    frame: Option<&Frame>,
    ends: Option<(EcadPoint2D, EcadPoint2D)>,
) -> (String, String) {
    match (frame, ends) {
        (Some(f), Some((l, r))) => (
            format!("{} {}", f.column_label(l), f.column_label(r)),
            format!("{} {}", f.row_label(l), f.row_label(r)),
        ),
        _ => ("? ?".to_owned(), "? ?".to_owned()),
    }
}

/// The left and right points of a run of labels: the first label starts as both;
/// a later one replaces the left only with a strictly smaller x and the right only
/// with a strictly larger x.
#[must_use]
pub fn label_ends(points: &[EcadPoint2D]) -> Option<(EcadPoint2D, EcadPoint2D)> {
    let first = *points.first()?;
    let (mut l, mut r) = (first, first);
    for p in &points[1..] {
        if p.x() < l.x() {
            l = *p;
        }
        if p.x() > r.x() {
            r = *p;
        }
    }
    Some((l, r))
}

/// The left and right points of wire ends (given per wire as end then start): the
/// smallest x preferring the larger y, the largest x preferring the smaller y.
#[must_use]
pub fn wire_ends(points: &[EcadPoint2D]) -> Option<(EcadPoint2D, EcadPoint2D)> {
    let first = *points.first()?;
    let (mut l, mut r) = (first, first);
    for p in &points[1..] {
        if p.x() < l.x() || (p.x() == l.x() && p.y() > l.y()) {
            l = *p;
        }
        if p.x() > r.x() || (p.x() == r.x() && p.y() < r.y()) {
            r = *p;
        }
    }
    Some((l, r))
}

/// Which kind of drawing a frame is placed in; decides the excluded layers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameContainer {
    /// A board.
    Board,
    /// A schematic or module sheet.
    Sheet,
    /// A library package.
    Package,
    /// A library symbol.
    Symbol,
}

/// Layers no frame may use in any container: pads, vias, unrouted, the origin
/// layers and the three restrict layers.
pub const FRAME_EXCLUDED_LAYERS: [usize; 8] = [17, 18, 19, 23, 24, 41, 42, 43];

/// The largest layer number a frame layer may name.
pub const MAX_LAYER_NUMBER: usize = 16_383;

/// Whether `layer` is excluded for a frame in `container`.
#[must_use]
pub fn frame_layer_excluded(layer: usize, container: FrameContainer) -> bool {
    FRAME_EXCLUDED_LAYERS.contains(&layer)
        || (container == FrameContainer::Package && (88..=99).contains(&layer))
        || (container == FrameContainer::Symbol
            && ((1..=80).contains(&layer) || (257..=304).contains(&layer)))
}

/// The arguments of one frame to create.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameArgs {
    /// First corner.
    pub c1: EcadPoint2D,
    /// Opposite corner.
    pub c2: EcadPoint2D,
    /// Layer number.
    pub layer: usize,
    /// Signed column count (default 8).
    pub columns: i32,
    /// Signed row count (default 5).
    pub rows: i32,
    /// Border mask (default 15).
    pub border: i32,
}

impl FrameArgs {
    /// Corners and layer with the default 8 columns, 5 rows and all four borders.
    #[must_use]
    pub fn new(c1: EcadPoint2D, c2: EcadPoint2D, layer: usize) -> Self {
        Self {
            c1,
            c2,
            layer,
            columns: DEFAULT_FRAME_COLUMNS,
            rows: DEFAULT_FRAME_ROWS,
            border: i32::from(DEFAULT_FRAME_BORDER),
        }
    }
}

fn check_coord(v: i32, what: &str) -> Result<(), EcadError> {
    if coord_ok(v) {
        Ok(())
    } else {
        Err(EcadError::caller(format!(
            "{what} {v} is outside -640000000..640000000"
        )))
    }
}

fn check_range(v: i32, lo: i32, hi: i32, what: &str) -> Result<(), EcadError> {
    if (lo..=hi).contains(&v) {
        Ok(())
    } else {
        Err(EcadError::caller(format!(
            "{what} {v} is outside {lo}..{hi}"
        )))
    }
}

fn check_distinct_corners(x1: i32, y1: i32, x2: i32, y2: i32) -> Result<(), EcadError> {
    if x1 == x2 || y1 == y2 {
        return Err(EcadError::caller("the corners must differ in x and y"));
    }
    Ok(())
}

/// Checks one frame to create (§13.4), in the original's order: the four corner
/// coordinates (±640 000 000), corners differing in x then y, the layer (1..16383,
/// defined, allowed in `container`, unlocked), the column count (−127..127), the
/// row count (−26..26) and the border mask (0..15).
pub fn check_frame_args(
    layers: &Layers,
    container: FrameContainer,
    a: &FrameArgs,
) -> Result<u8, EcadError> {
    check_coord(a.c1.x(), "x1")?;
    check_coord(a.c1.y(), "y1")?;
    check_coord(a.c2.x(), "x2")?;
    check_coord(a.c2.y(), "y2")?;
    check_distinct_corners(a.c1.x(), a.c1.y(), a.c2.x(), a.c2.y())?;
    check_frame_layer(layers, container, a.layer)?;
    if layers.is_locked(a.layer) {
        return Err(EcadError::caller(format!("layer {} is locked", a.layer)));
    }
    check_range(a.columns, -127, 127, "the column count")?;
    check_range(a.rows, -26, 26, "the row count")?;
    check_range(a.border, 0, 15, "the border mask")?;
    Ok(u8::try_from(a.border).unwrap_or(DEFAULT_FRAME_BORDER))
}

fn check_frame_layer(
    layers: &Layers,
    container: FrameContainer,
    layer: usize,
) -> Result<(), EcadError> {
    if !(1..=MAX_LAYER_NUMBER).contains(&layer) {
        return Err(EcadError::caller(format!(
            "the layer {layer} is outside 1..{MAX_LAYER_NUMBER}"
        )));
    }
    if layers.item_by_number(layer).is_none() || frame_layer_excluded(layer, container) {
        return Err(EcadError::caller(format!(
            "a frame cannot be placed on layer {layer}"
        )));
    }
    Ok(())
}

/// Checks a batch of frames (`addByPointPairs`): at least one, equal lengths, then
/// every frame; nothing is created unless all pass. Errors on a corner name the row.
pub fn check_frame_batch(
    layers: &Layers,
    container: FrameContainer,
    points1: &[EcadPoint2D],
    points2: &[EcadPoint2D],
    template: FrameArgs,
) -> Result<Vec<(FrameArgs, u8)>, EcadError> {
    if points1.is_empty() {
        return Err(EcadError::caller("points1: at least one item required"));
    }
    if points2.len() != points1.len() {
        return Err(EcadError::caller(format!(
            "points2 has {} items, points1 has {}",
            points2.len(),
            points1.len()
        )));
    }
    let mut out = Vec::with_capacity(points1.len());
    for (i, (c1, c2)) in points1.iter().zip(points2).enumerate() {
        let a = FrameArgs {
            c1: *c1,
            c2: *c2,
            ..template
        };
        for (v, which) in [(c1.x(), 1), (c1.y(), 1), (c2.x(), 2), (c2.y(), 2)] {
            if !coord_ok(v) {
                return Err(EcadError::caller(format!(
                    "points{which}[{i}]: the coordinate {v} is outside -640000000..640000000"
                )));
            }
        }
        if c1.x() == c2.x() || c1.y() == c2.y() {
            return Err(EcadError::caller(format!(
                "points1[{i}]: the corners must differ in x and y"
            )));
        }
        let border = check_frame_args(layers, container, &a)?;
        out.push((a, border));
    }
    Ok(out)
}

/// One change to a frame (the §13.4 setters).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameEdit {
    /// `x1`: must stay below `x2`.
    X1(i32),
    /// `y1`: must stay below `y2`.
    Y1(i32),
    /// `x2`: must stay above `x1`.
    X2(i32),
    /// `y2`: must stay above `y1`.
    Y2(i32),
    /// `lowerLeft`: must stay strictly below-left of the upper-right corner.
    LowerLeft(EcadPoint2D),
    /// `upperRight`: must stay strictly above-right of the lower-left corner.
    UpperRight(EcadPoint2D),
    /// `setCorners(c1, c2)`: any order, stored normalised.
    Corners(EcadPoint2D, EcadPoint2D),
    /// `border` (0..15).
    Border(i32),
    /// `columns` (−127..127).
    Columns(i32),
    /// `rows` (−26..26).
    Rows(i32),
    /// `layer`.
    Layer(usize),
}

impl Frame {
    /// `width` = x2 − x1.
    #[must_use]
    pub fn width(&self) -> i64 {
        i64::from(self.x2) - i64::from(self.x1)
    }

    /// `height` = y2 − y1.
    #[must_use]
    pub fn height(&self) -> i64 {
        i64::from(self.y2) - i64::from(self.y1)
    }

    /// `editable`: false when the frame's own lock is set or its layer is locked.
    #[must_use]
    pub fn editable(&self, layers: &Layers) -> bool {
        !self.locked && !layers.is_locked(self.layer)
    }

    /// Applies one setter. A locked frame or layer refuses first; then the value's
    /// own checks; nothing changes on failure.
    pub fn edit(
        &mut self,
        layers: &Layers,
        container: FrameContainer,
        edit: FrameEdit,
    ) -> Result<(), EcadError> {
        if !self.editable(layers) {
            return Err(EcadError::caller("the frame is locked"));
        }
        let less = |what: &str| EcadError::caller(format!("{what} must be less than its opposite"));
        let greater =
            |what: &str| EcadError::caller(format!("{what} must be greater than its opposite"));
        match edit {
            FrameEdit::X1(v) => {
                check_coord(v, "x1")?;
                if v >= self.x2 {
                    return Err(less("x1"));
                }
                self.x1 = v;
            }
            FrameEdit::Y1(v) => {
                check_coord(v, "y1")?;
                if v >= self.y2 {
                    return Err(less("y1"));
                }
                self.y1 = v;
            }
            FrameEdit::X2(v) => {
                check_coord(v, "x2")?;
                if v <= self.x1 {
                    return Err(greater("x2"));
                }
                self.x2 = v;
            }
            FrameEdit::Y2(v) => {
                check_coord(v, "y2")?;
                if v <= self.y1 {
                    return Err(greater("y2"));
                }
                self.y2 = v;
            }
            FrameEdit::LowerLeft(p) => {
                check_coord(p.x(), "x1")?;
                if p.x() >= self.x2 {
                    return Err(less("x1"));
                }
                check_coord(p.y(), "y1")?;
                if p.y() >= self.y2 {
                    return Err(less("y1"));
                }
                self.x1 = p.x();
                self.y1 = p.y();
            }
            FrameEdit::UpperRight(p) => {
                check_coord(p.x(), "x2")?;
                if p.x() <= self.x1 {
                    return Err(greater("x2"));
                }
                check_coord(p.y(), "y2")?;
                if p.y() <= self.y1 {
                    return Err(greater("y2"));
                }
                self.x2 = p.x();
                self.y2 = p.y();
            }
            FrameEdit::Corners(c1, c2) => {
                check_coord(c1.x(), "x1")?;
                check_coord(c1.y(), "y1")?;
                check_coord(c2.x(), "x2")?;
                check_coord(c2.y(), "y2")?;
                check_distinct_corners(c1.x(), c1.y(), c2.x(), c2.y())?;
                self.x1 = c1.x().min(c2.x());
                self.y1 = c1.y().min(c2.y());
                self.x2 = c1.x().max(c2.x());
                self.y2 = c1.y().max(c2.y());
            }
            FrameEdit::Border(v) => {
                check_range(v, 0, 15, "the border mask")?;
                self.border = u8::try_from(v).unwrap_or(self.border);
            }
            FrameEdit::Columns(v) => {
                check_range(v, -127, 127, "the column count")?;
                self.columns = v;
            }
            FrameEdit::Rows(v) => {
                check_range(v, -26, 26, "the row count")?;
                self.rows = v;
            }
            FrameEdit::Layer(l) => {
                if !(1..=MAX_LAYER_NUMBER).contains(&l) {
                    return Err(EcadError::caller(format!(
                        "the layer {l} is outside 1..{MAX_LAYER_NUMBER}"
                    )));
                }
                if l == self.layer {
                    return Ok(());
                }
                if (41..=43).contains(&self.layer) {
                    return Err(EcadError::caller(format!(
                        "the frame must stay on layer {}",
                        self.layer
                    )));
                }
                check_frame_layer(layers, container, l)?;
                if layers.is_locked(l) {
                    return Err(EcadError::caller(format!("layer {l} is locked")));
                }
                self.layer = l;
            }
        }
        Ok(())
    }
}

/// A frame drawn on a schematic or module sheet.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SheetFrame {
    pub(crate) sheet: SheetId,
    pub(crate) frame: Frame,
}

impl SheetFrame {
    /// The sheet the frame is on.
    #[must_use]
    pub fn sheet(&self) -> SheetId {
        self.sheet
    }

    /// The frame.
    #[must_use]
    pub fn frame(&self) -> &Frame {
        &self.frame
    }
}

/// An instance placement: origin x, origin y, angle and mirror.
type Placement = (i32, i32, f64, bool);

/// Maps a sheet point into the symbol coordinates of an instance placed at
/// `(x, y)` with `angle` and `mirror`: the inverse of the placement transform.
fn to_symbol(p: EcadPoint2D, x: i32, y: i32, angle: f64, mirror: bool) -> EcadPoint2D {
    // The placement rotates and then mirrors, so undo the mirror first.
    let dx = p.x().saturating_sub(x);
    let dx = if mirror { dx.saturating_neg() } else { dx };
    let dy = p.y().saturating_sub(y);
    let back = (360 - (angle as i32).rem_euclid(360)) % 360;
    let (rx, ry) = rotate_mirror(dx, dy, f64::from(back), false);
    EcadPoint2D::create(rx, ry)
}

impl Schematic {
    /// `Sheet.frames.addByTwoPoints(c1, c2, layer, columns, rows, border)` (§13.4).
    pub fn add_frame(&mut self, sheet: SheetId, args: FrameArgs) -> Result<FrameId, EcadError> {
        if self.sheet(sheet).is_none() {
            return Err(EcadError::caller("the sheet does not exist"));
        }
        let border = check_frame_args(&self.layers, FrameContainer::Sheet, &args)?;
        let frame = Frame::new(
            args.c1,
            args.c2,
            args.layer,
            args.columns,
            args.rows,
            border,
        );
        let id = frame.id;
        self.frames.push(SheetFrame { sheet, frame });
        Ok(id)
    }

    /// `Sheet.frames.addByPointPairs(points1, points2, layer, columns, rows, border)`:
    /// all or nothing.
    pub fn add_frames(
        &mut self,
        sheet: SheetId,
        points1: &[EcadPoint2D],
        points2: &[EcadPoint2D],
        template: FrameArgs,
    ) -> Result<Vec<FrameId>, EcadError> {
        if self.sheet(sheet).is_none() {
            return Err(EcadError::caller("the sheet does not exist"));
        }
        let checked = check_frame_batch(
            &self.layers,
            FrameContainer::Sheet,
            points1,
            points2,
            template,
        )?;
        Ok(checked
            .into_iter()
            .map(|(a, border)| {
                let frame = Frame::new(a.c1, a.c2, a.layer, a.columns, a.rows, border);
                let id = frame.id;
                self.frames.push(SheetFrame { sheet, frame });
                id
            })
            .collect())
    }

    /// The sheet frame with id `id`.
    #[must_use]
    pub fn frame(&self, id: FrameId) -> Option<&Frame> {
        self.frames.iter().map(|f| &f.frame).find(|f| f.id == id)
    }

    /// Applies one Frame setter (§13.4) to sheet frame `id`.
    pub fn edit_frame(&mut self, id: FrameId, edit: FrameEdit) -> Result<(), EcadError> {
        let layers = &self.layers;
        let f = self
            .frames
            .iter_mut()
            .map(|f| &mut f.frame)
            .find(|f| f.id == id)
            .ok_or_else(|| EcadError::caller("this frame was deleted"))?;
        f.edit(layers, FrameContainer::Sheet, edit)
    }

    /// The frames of sheet `sheet`, in drawing order.
    #[must_use]
    pub fn sheet_frames(&self, sheet: SheetId) -> Vec<&Frame> {
        self.frames
            .iter()
            .filter(|f| f.sheet == sheet)
            .map(|f| &f.frame)
            .collect()
    }

    /// `Frame.deleteMe`: refused while the frame or its layer is locked.
    pub fn delete_frame(&mut self, id: FrameId) -> Result<(), EcadError> {
        let f = self
            .frames
            .iter()
            .find(|f| f.frame.id == id)
            .ok_or_else(|| EcadError::caller("the frame does not exist"))?;
        if f.frame.locked {
            return Err(EcadError::caller("the frame is locked"));
        }
        if self.layers.is_locked(f.frame.layer) {
            return Err(EcadError::caller("the frame's layer is locked"));
        }
        self.frames.retain(|f| f.frame.id != id);
        Ok(())
    }

    /// The frame the cell grid of sheet `sheet` uses, with the placement of the
    /// instance whose symbol holds it (`None` for a frame drawn on the sheet): the
    /// first frame on the sheet, else the first frame inside a placed gate symbol,
    /// instances in sheet order.
    fn grid_frame(&self, sheet: SheetId) -> Option<(&Frame, Option<Placement>)> {
        if let Some(f) = self.frames.iter().find(|f| f.sheet == sheet) {
            return Some((&f.frame, None));
        }
        self.instances
            .iter()
            .filter(|i| i.sheet == sheet)
            .find_map(|i| {
                let part = self.part(i.part)?;
                let gate = part.definition.gates.iter().find(|g| g.name == i.gate)?;
                gate.frames
                    .first()
                    .map(|f| (f, Some((i.x, i.y, i.angle, i.mirror))))
            })
    }

    fn grid_point(place: Option<Placement>, p: EcadPoint2D) -> EcadPoint2D {
        match place {
            Some((x, y, angle, mirror)) => to_symbol(p, x, y, angle, mirror),
            None => p,
        }
    }

    /// `Net.columnRange` and `Net.rowRange` of net `net` on sheet `sheet`:
    /// cross-reference labels if the net has any there, else plain labels, else
    /// wire ends; two tokens, `? ?` without a frame or without such points.
    #[must_use]
    pub fn net_ranges(&self, net: NetId, sheet: SheetId) -> (String, String) {
        let segs: Vec<_> = self
            .segments
            .iter()
            .filter(|s| s.sheet == sheet && s.owner == SegmentOwner::Net(net))
            .collect();
        let labels: Vec<_> = segs
            .iter()
            .flat_map(|s| s.labels.iter().filter_map(|l| self.label(*l)))
            .collect();
        let xref: Vec<EcadPoint2D> = labels
            .iter()
            .filter(|l| l.xref)
            .map(|l| l.position)
            .collect();
        let plain: Vec<EcadPoint2D> = labels.iter().map(|l| l.position).collect();
        let ends = if !xref.is_empty() {
            label_ends(&xref)
        } else if !plain.is_empty() {
            label_ends(&plain)
        } else {
            let pts: Vec<EcadPoint2D> = segs
                .iter()
                .flat_map(|s| s.wires.iter().filter_map(|w| self.wire(*w)))
                .flat_map(|w| [w.end, w.start])
                .collect();
            wire_ends(&pts)
        };
        let Some((frame, place)) = self.grid_frame(sheet) else {
            return range_strings(None, ends);
        };
        let ends = ends.map(|(l, r)| (Self::grid_point(place, l), Self::grid_point(place, r)));
        range_strings(Some(frame), ends)
    }

    /// `Net.columnRange` on sheet `sheet` (see [`net_ranges`](Self::net_ranges)).
    #[must_use]
    pub fn net_column_range(&self, net: NetId, sheet: SheetId) -> String {
        self.net_ranges(net, sheet).0
    }

    /// `Net.rowRange` on sheet `sheet` (see [`net_ranges`](Self::net_ranges)).
    #[must_use]
    pub fn net_row_range(&self, net: NetId, sheet: SheetId) -> String {
        self.net_ranges(net, sheet).1
    }

    /// `Instance.column` and `Instance.row`: the cell of the instance origin in its
    /// sheet's grid frame; `?` without one.
    #[must_use]
    pub fn instance_cell(&self, id: InstanceId) -> Option<(String, String)> {
        let inst = self.instance(id)?;
        let o = EcadPoint2D::create(inst.x, inst.y);
        Some(match self.grid_frame(inst.sheet) {
            Some((f, place)) => {
                let p = Self::grid_point(place, o);
                (f.column_label(p), f.row_label(p))
            }
            None => ("?".to_owned(), "?".to_owned()),
        })
    }

    /// `ModuleInstance.column` and `.row`: the cell of the module instance origin
    /// in its sheet's grid frame; `?` without one.
    #[must_use]
    pub fn module_instance_cell(&self, id: ModuleInstanceId) -> Option<(String, String)> {
        let mi = self.module_instances.iter().find(|m| m.id == id)?;
        let o = EcadPoint2D::create(mi.x, mi.y);
        Some(match self.grid_frame(mi.sheet) {
            Some((f, place)) => {
                let p = Self::grid_point(place, o);
                (f.column_label(p), f.row_label(p))
            }
            None => ("?".to_owned(), "?".to_owned()),
        })
    }
}

impl Board {
    /// `Board.frames.addByTwoPoints(c1, c2, layer, columns, rows, border)` (§13.4).
    pub fn add_frame(&mut self, args: FrameArgs) -> Result<FrameId, EcadError> {
        let border = check_frame_args(&self.layers, FrameContainer::Board, &args)?;
        let frame = Frame::new(
            args.c1,
            args.c2,
            args.layer,
            args.columns,
            args.rows,
            border,
        );
        let id = frame.id;
        self.frames.push(frame);
        Ok(id)
    }

    /// `Board.frames.addByPointPairs(...)`: all or nothing.
    pub fn add_frames(
        &mut self,
        points1: &[EcadPoint2D],
        points2: &[EcadPoint2D],
        template: FrameArgs,
    ) -> Result<Vec<FrameId>, EcadError> {
        let checked = check_frame_batch(
            &self.layers,
            FrameContainer::Board,
            points1,
            points2,
            template,
        )?;
        Ok(checked
            .into_iter()
            .map(|(a, border)| {
                let frame = Frame::new(a.c1, a.c2, a.layer, a.columns, a.rows, border);
                let id = frame.id;
                self.frames.push(frame);
                id
            })
            .collect())
    }

    /// Applies one Frame setter (§13.4) to board frame `id`.
    pub fn edit_frame(&mut self, id: FrameId, edit: FrameEdit) -> Result<(), EcadError> {
        let layers = &self.layers;
        let f = self
            .frames
            .iter_mut()
            .find(|f| f.id == id)
            .ok_or_else(|| EcadError::caller("this frame was deleted"))?;
        f.edit(layers, FrameContainer::Board, edit)
    }

    /// `Frame.deleteMe` on a board frame: refused while the frame is locked, then
    /// while its layer is locked.
    pub fn delete_frame(&mut self, id: FrameId) -> Result<(), EcadError> {
        let f = self
            .frames
            .iter()
            .find(|f| f.id == id)
            .ok_or_else(|| EcadError::caller("this frame was deleted"))?;
        if f.locked {
            return Err(EcadError::caller("the frame is locked"));
        }
        if self.layers.is_locked(f.layer) {
            return Err(EcadError::caller("the frame's layer is locked"));
        }
        self.frames.retain(|f| f.id != id);
        Ok(())
    }

    /// The board's frames, in drawing order.
    #[must_use]
    pub fn frames(&self) -> &[Frame] {
        &self.frames
    }

    /// `Element.column` and `Element.row`: the cell of the element origin in the
    /// first frame drawn on the board; `?` without one.
    #[must_use]
    pub fn element_cell(&self, id: ElementId) -> Option<(String, String)> {
        let e = self.element(id)?;
        let o = EcadPoint2D::create(e.x, e.y);
        Some(match self.frames.first() {
            Some(f) => (f.column_label(o), f.row_label(o)),
            None => ("?".to_owned(), "?".to_owned()),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: i32, y: i32) -> EcadPoint2D {
        EcadPoint2D::create(x, y)
    }

    fn f(columns: i32, rows: i32) -> Frame {
        Frame::new(p(0, 0), p(10_438_400, 7_438_400), 97, columns, rows, 15)
    }

    #[test]
    fn corners_are_normalised_and_inner_area_drops_bordered_strips() {
        let fr = Frame::new(p(10, 20), p(-5, 3), 97, 8, 5, 15);
        assert_eq!((fr.lower_left(), fr.upper_right()), (p(-5, 3), p(10, 20)));
        assert_eq!(
            f(8, 5).inner(),
            (1_219_200, 1_219_200, 9_219_200, 6_219_200)
        );
        let open = Frame::new(p(0, 0), p(100, 100), 97, 8, 5, BORDER_LEFT);
        assert_eq!(open.inner(), (1_219_200, 0, 100, 100));
    }

    #[test]
    fn wires_only_example() {
        let ends = wire_ends(&[
            p(6_500_000, 5_500_000),
            p(2_000_000, 5_500_000),
            p(6_500_000, 2_000_000),
            p(6_500_000, 5_500_000),
        ]);
        assert_eq!(
            ends,
            Some((p(2_000_000, 5_500_000), p(6_500_000, 2_000_000)))
        );
        let (c, r) = range_strings(Some(&f(8, 5)), ends);
        assert_eq!((c.as_str(), r.as_str()), ("1 6", "A E"));
    }

    #[test]
    fn far_edge_and_negative_counts() {
        let ends = wire_ends(&[p(9_219_200, 1_219_200), p(500_000, 7_000_000)]);
        let (c, r) = range_strings(Some(&f(8, 5)), ends);
        assert_eq!((c.as_str(), r.as_str()), ("1 9", "A F"));
        let (c, r) = range_strings(Some(&f(-8, -5)), ends);
        assert_eq!((c.as_str(), r.as_str()), ("8 ?", "E ?"));
    }

    #[test]
    fn zero_counts_and_no_frame() {
        let ends = wire_ends(&[p(5_000_000, 3_000_000), p(500_000, 3_000_000)]);
        let (c, r) = range_strings(Some(&f(0, 5)), ends);
        assert_eq!((c.as_str(), r.as_str()), ("1 ?", "D D"));
        assert_eq!(f(8, 0).row_label(p(0, 9_000_000)), "A");
        assert_eq!(f(8, 0).row_label(p(0, 3_000_000)), "?");
        let (c, r) = range_strings(None, ends);
        assert_eq!((c.as_str(), r.as_str()), ("? ?", "? ?"));
    }

    #[test]
    fn boundaries_and_labels() {
        let fr = f(8, 5);
        // An interior boundary takes the cell to the right / below.
        assert_eq!(fr.column_index(2_219_200), 2);
        assert_eq!(fr.row_index(5_219_200), 2);
        assert_eq!(fr.column_index(1_219_200), 1);
        assert_eq!(fr.row_index(6_219_200), 1);
        assert_eq!(row_label(26), "Z");
        assert_eq!(row_label(27), "[");
        assert_eq!(column_label(128), "128");
        // An inner size smaller than the count gives cell size 0.
        let tiny = Frame::new(p(0, 0), p(5, 5), 97, 8, 5, 0);
        assert_eq!(tiny.column_index(2), 0);
    }

    use crate::enums::{BendStyles, NetMergePolicies};
    use crate::schematic::fixtures::place;

    const FAIL: NetMergePolicies = NetMergePolicies::FailOnConflictNetMergePolicy;

    fn fa(
        c1: EcadPoint2D,
        c2: EcadPoint2D,
        layer: usize,
        columns: i32,
        rows: i32,
        border: i32,
    ) -> FrameArgs {
        FrameArgs {
            c1,
            c2,
            layer,
            columns,
            rows,
            border,
        }
    }

    #[test]
    fn creation_checks_run_in_order() {
        let mut sch = Schematic::new("t.sch");
        let s = sch.sheets()[0].id();
        // Corners first: equal x is reported even with a bad layer and counts.
        let e = sch
            .add_frame(s, fa(p(5, 0), p(5, 9), 1, 999, 999, 99))
            .unwrap_err();
        assert!(e.text().contains("differ"), "{}", e.text());
        let e = sch
            .add_frame(s, fa(p(0, 0), p(640_000_001, 9), 97, 8, 5, 15))
            .unwrap_err();
        assert!(e.text().contains("x2"), "{}", e.text());
        // Then the layer, before the counts.
        let e = sch
            .add_frame(s, fa(p(0, 0), p(9, 9), 0, 999, 5, 15))
            .unwrap_err();
        assert!(e.text().contains("layer"), "{}", e.text());
        let e = sch
            .add_frame(s, fa(p(0, 0), p(9, 9), 97, 999, 999, 15))
            .unwrap_err();
        assert!(e.text().contains("column"), "{}", e.text());
        assert!(frame_layer_excluded(300, FrameContainer::Symbol));
        assert!(!frame_layer_excluded(300, FrameContainer::Sheet));
        assert_eq!(
            FrameArgs::new(p(0, 0), p(1, 1), 97),
            fa(p(0, 0), p(1, 1), 97, 8, 5, 15)
        );
    }

    #[test]
    fn batches_are_all_or_nothing() {
        let mut sch = Schematic::new("t.sch");
        let s = sch.sheets()[0].id();
        let t = FrameArgs::new(p(0, 0), p(0, 0), 97);
        assert!(sch.add_frames(s, &[], &[], t).is_err());
        assert!(sch.add_frames(s, &[p(0, 0)], &[], t).is_err());
        let e = sch
            .add_frames(s, &[p(0, 0), p(3, 3)], &[p(9, 9), p(3, 8)], t)
            .unwrap_err();
        assert!(e.text().starts_with("points1[1]"), "{}", e.text());
        assert!(sch.sheet_frames(s).is_empty());
        let ids = sch
            .add_frames(s, &[p(0, 0), p(9, 9)], &[p(5, 5), p(1, 1)], t)
            .unwrap();
        assert_eq!(ids.len(), 2);
        assert_eq!(sch.frame(ids[1]).unwrap().lower_left(), p(1, 1));
    }

    #[test]
    fn setters_keep_corner_order_and_respect_locks() {
        let mut sch = Schematic::new("t.sch");
        let s = sch.sheets()[0].id();
        let id = sch
            .add_frame(s, fa(p(0, 0), p(100, 50), 97, 8, 5, 15))
            .unwrap();
        assert_eq!(
            (
                sch.frame(id).unwrap().width(),
                sch.frame(id).unwrap().height()
            ),
            (100, 50)
        );
        assert!(sch.edit_frame(id, FrameEdit::X1(100)).is_err());
        assert!(sch.edit_frame(id, FrameEdit::Y2(0)).is_err());
        sch.edit_frame(id, FrameEdit::X1(99)).unwrap();
        // A two-axis change with one bad axis changes nothing.
        assert!(sch.edit_frame(id, FrameEdit::LowerLeft(p(10, 60))).is_err());
        assert_eq!(sch.frame(id).unwrap().lower_left(), p(99, 0));
        sch.edit_frame(id, FrameEdit::UpperRight(p(200, 70)))
            .unwrap();
        sch.edit_frame(id, FrameEdit::Corners(p(30, 40), p(10, 20)))
            .unwrap();
        assert_eq!(sch.frame(id).unwrap().upper_right(), p(30, 40));
        assert!(
            sch.edit_frame(id, FrameEdit::Corners(p(1, 1), p(1, 5)))
                .is_err()
        );
        assert!(sch.edit_frame(id, FrameEdit::Border(16)).is_err());
        sch.edit_frame(id, FrameEdit::Columns(-127)).unwrap();
        assert!(sch.edit_frame(id, FrameEdit::Rows(-27)).is_err());
        assert!(sch.edit_frame(id, FrameEdit::Layer(41)).is_err());
        sch.edit_frame(id, FrameEdit::Layer(97)).unwrap();
        sch.layers_mut()
            .item_by_number_mut(97)
            .unwrap()
            .set_locked(true);
        assert!(!sch.frame(id).unwrap().editable(sch.layers()));
        let e = sch.edit_frame(id, FrameEdit::Rows(3)).unwrap_err();
        assert_eq!(e.text(), "the frame is locked");
        let e = sch.delete_frame(id).unwrap_err();
        assert!(e.text().contains("layer"), "{}", e.text());
        let mut b = Board::new("b.brd");
        let bf = b.add_frame(FrameArgs::new(p(0, 0), p(9, 9), 48)).unwrap();
        b.edit_frame(bf, FrameEdit::Layer(49)).unwrap();
        b.delete_frame(bf).unwrap();
        assert!(b.edit_frame(bf, FrameEdit::Rows(1)).is_err());
    }
    const HV: BendStyles = BendStyles::HorizontalThenVerticalBendStyle;

    fn sheet_with_frame(columns: i32, rows: i32) -> (Schematic, SheetId) {
        let mut sch = Schematic::new("t.sch");
        let s = sch.sheets()[0].id();
        sch.add_frame(
            s,
            fa(p(10_438_400, 7_438_400), p(0, 0), 97, columns, rows, 15),
        )
        .unwrap();
        (sch, s)
    }

    #[test]
    fn net_ranges_follow_wires_then_labels_then_xref_labels() {
        let (mut sch, s) = sheet_with_frame(8, 5);
        let r = sch
            .add_by_path(
                s,
                &[
                    p(2_000_000, 5_500_000),
                    p(6_500_000, 5_500_000),
                    p(6_500_000, 2_000_000),
                ],
                "",
                None,
                FAIL,
                HV,
            )
            .unwrap();
        assert_eq!(sch.net_column_range(r.net, s), "1 6");
        assert_eq!(sch.net_row_range(r.net, s), "A E");
        let seg = sch.net_segments(r.net)[0].id();
        sch.add_label(seg, p(8_000_000, 3_000_000), 0.0, false)
            .unwrap();
        assert_eq!(
            sch.net_ranges(r.net, s),
            ("7 7".to_owned(), "D D".to_owned())
        );
        sch.add_label(seg, p(3_000_000, 6_000_000), 0.0, true)
            .unwrap();
        assert_eq!(
            sch.net_ranges(r.net, s),
            ("2 2".to_owned(), "A A".to_owned())
        );
        // Another sheet without a frame: unknown.
        let s2 = sch.add_sheet("", "").unwrap();
        assert_eq!(
            sch.net_ranges(r.net, s2),
            ("? ?".to_owned(), "? ?".to_owned())
        );
    }

    #[test]
    fn symbol_frame_is_used_through_the_instance_placement() {
        let mut sch = Schematic::new("t.sch");
        let s = sch.sheets()[0].id();
        let inst = place(&mut sch, s, "R", 1_000_000, 0);
        assert_eq!(
            sch.instance_cell(inst),
            Some(("?".to_owned(), "?".to_owned()))
        );
        // A frame inside the gate symbol: symbol x 0..10 438 400, y 0..7 438 400.
        let part = sch.instance(inst).unwrap().part();
        let pi = sch.parts.iter().position(|pt| pt.id == part).unwrap();
        sch.parts[pi].definition.gates[0].frames.push(Frame::new(
            p(0, 0),
            p(10_438_400, 7_438_400),
            97,
            8,
            5,
            15,
        ));
        // Rotated by 90: sheet point (x0 - 3.5M, 2.5M) maps to symbol (2.5M, 3.5M).
        sch.instances
            .iter_mut()
            .find(|i| i.id == inst)
            .unwrap()
            .angle = 90.0;
        let r = sch
            .add_by_path(
                s,
                &[p(-2_500_000, 2_500_000), p(-2_500_000, 3_000_000)],
                "",
                None,
                FAIL,
                HV,
            )
            .unwrap();
        // Symbol points: (2.5M, 3.5M) and (3.0M, 3.5M): columns 2 and 2, row C.
        assert_eq!(
            sch.net_ranges(r.net, s),
            ("2 2".to_owned(), "C C".to_owned())
        );
        // The instance origin maps to the symbol origin: outside, clamped.
        assert_eq!(
            sch.instance_cell(inst),
            Some(("1".to_owned(), "E".to_owned()))
        );
        // A frame on the sheet wins over symbol frames.
        sch.add_frame(s, fa(p(0, 0), p(10_438_400, 7_438_400), 97, -8, 5, 15))
            .unwrap();
        assert_eq!(
            sch.instance_cell(inst),
            Some(("8".to_owned(), "E".to_owned()))
        );
    }

    #[test]
    fn frame_creator_checks() {
        let mut sch = Schematic::new("t.sch");
        let s = sch.sheets()[0].id();
        let c = (p(0, 0), p(100, 100));
        assert!(sch.add_frame(s, fa(c.0, c.1, 97, 128, 5, 15)).is_err());
        assert!(sch.add_frame(s, fa(c.0, c.1, 97, -127, -26, 0)).is_ok());
        assert!(sch.add_frame(s, fa(c.0, c.1, 97, 8, 27, 15)).is_err());
        assert!(sch.add_frame(s, fa(c.0, c.1, 97, 8, 5, 16)).is_err());
        assert!(sch.add_frame(s, fa(c.0, c.1, 97, 8, 5, -1)).is_err());
        assert!(
            sch.add_frame(s, fa(c.0, c.1, 1, 8, 5, 15)).is_err(),
            "not defined on a sheet"
        );
        assert!(frame_layer_excluded(41, FrameContainer::Sheet));
        assert!(frame_layer_excluded(95, FrameContainer::Package));
        assert!(frame_layer_excluded(16, FrameContainer::Symbol));
        assert!(!frame_layer_excluded(48, FrameContainer::Board));
        let mut b = Board::new("b.brd");
        assert!(b.add_frame(fa(c.0, c.1, 41, 8, 5, 15)).is_err());
        let id = b
            .add_frame(fa(p(0, 0), p(10_438_400, 7_438_400), 48, 8, 5, 15))
            .unwrap();
        assert_eq!(b.frames()[0].id(), id);
        let e = b
            .insert_element("R1", "", "", true, p(4_500_000, 4_500_000))
            .unwrap();
        assert_eq!(b.element_cell(e), Some(("4".to_owned(), "B".to_owned())));
        sch.delete_frame(sch.sheet_frames(s)[0].id()).unwrap();
        assert_eq!(sch.sheet_frames(s).len(), 0);
    }

    #[test]
    fn label_ends_keep_the_earlier_on_ties() {
        let ends = label_ends(&[p(5, 1), p(5, 9), p(2, 3), p(2, 0), p(8, 4)]);
        assert_eq!(ends, Some((p(2, 3), p(8, 4))));
    }
}
