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

use crate::ids::FrameId;
use crate::units::EcadPoint2D;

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

    #[test]
    fn label_ends_keep_the_earlier_on_ties() {
        let ends = label_ends(&[p(5, 1), p(5, 9), p(2, 3), p(2, 0), p(8, 4)]);
        assert_eq!(ends, Some((p(2, 3), p(8, 4))));
    }
}
