//! Structuring elements: a small cell map with a centre cell, slid over a larger map to
//! compare or reduce it window by window.

use crate::cellmap::{AliveCell, Cell, Cellmap};

/// A cell map with a centre cell.
#[derive(Clone, Debug, PartialEq)]
pub struct StructuringElement {
    /// The element's cells.
    pub map: Cellmap,
    /// Row of the centre cell.
    pub cen_row: u32,
    /// Column of the centre cell.
    pub cen_col: u32,
}

impl StructuringElement {
    /// An element from a cell map and its centre cell.
    pub fn new(map: Cellmap, cen_row: u32, cen_col: u32) -> StructuringElement {
        StructuringElement {
            map,
            cen_row,
            cen_col,
        }
    }

    /// Row of the centre cell.
    pub fn get_se_cen_row(&self) -> u32 {
        self.cen_row
    }

    /// Column of the centre cell.
    pub fn get_se_cen_col(&self) -> u32 {
        self.cen_col
    }

    /// Sets the centre cell.
    pub fn set_se_cen(&mut self, row: u32, col: u32) {
        self.cen_row = row;
        self.cen_col = col;
    }

    /// Sets the centre column.
    pub fn set_se_cen_col(&mut self, col: u32) {
        self.cen_col = col;
    }

    /// Sets the centre row.
    pub fn set_se_cen_row(&mut self, row: u32) {
        self.cen_row = row;
    }
}

/// How an element is slid over a map.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaskStrategy {
    /// Not a strategy.
    None = 0,
    /// Every window position, row after row.
    Full = 1,
    /// Along columns.
    Column = 2,
    /// Along rows.
    Row = 3,
    /// Along both.
    Both = 4,
}

/// The element and the map differ in a way the operation cannot take.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InvalidInput;

/// Combines a map cell with the element cell over it.
pub type CellOp = Box<dyn Fn(Cell, Cell) -> Cell>;

/// Folds the combined cells of one window into one value.
pub type AccumulateOp = Box<dyn Fn(Cell, Cell) -> Cell>;

/// A structuring element with the two steps that turn a window into one cell.
pub struct StructuringElementOperation {
    /// The element.
    pub element: StructuringElement,
    /// Combines a map cell (first) with the element cell over it (second).
    pub cell_op: CellOp,
    /// Folds the combined cells: running value first, next combined cell second.
    pub accumulate: AccumulateOp,
}

impl std::fmt::Debug for StructuringElementOperation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StructuringElementOperation")
            .field("element", &self.element)
            .finish()
    }
}

impl StructuringElementOperation {
    /// An operation.
    pub fn new(element: StructuringElement, cell_op: CellOp, accumulate: AccumulateOp) -> Self {
        StructuringElementOperation {
            element,
            cell_op,
            accumulate,
        }
    }

    /// Combines each window cell with the element cell at the same place, then folds the
    /// results into `acc`.
    pub fn apply_structuring_element(&self, map: &Cellmap, window: &[usize], acc: &mut Cell) {
        let combined: Vec<Cell> = window
            .iter()
            .zip(self.element.map.cells())
            .map(|(&i, &se)| (self.cell_op)(map.cells()[i], se))
            .collect();
        let mut value = *acc;
        for c in combined {
            value = (self.accumulate)(value, c);
        }
        *acc = value;
    }

    fn windows(&self, map: &Cellmap, at: impl Fn(u32, u32) -> (f64, f64)) -> Vec<AliveCell> {
        let se_rows = self.element.map.rows();
        let se_cols = self.element.map.cols();
        let mut alive = Vec::new();
        let mut r = 0;
        loop {
            let mut c = 0;
            loop {
                let window = map.get_cells(r, se_rows + r, c, se_cols + c);
                let mut acc = Cell(0);
                self.apply_structuring_element(map, &window, &mut acc);
                let (x, y) = at(r, c);
                alive.push(AliveCell { cell: acc, x, y });
                c += 1;
                if c > map.cols().wrapping_sub(se_cols) {
                    break;
                }
            }
            r += 1;
            if r > map.rows().wrapping_sub(se_rows) {
                break;
            }
        }
        alive
    }

    /// The element's result at every window position, each placed at the window's centre
    /// cell. Only [`MaskStrategy::Full`] slides the element; [`MaskStrategy::Column`] gives an
    /// empty map and the other strategies are refused, as is a map smaller than the element.
    pub fn diff(&self, map: &Cellmap, strategy: MaskStrategy) -> Result<Cellmap, InvalidInput> {
        if !matches!(strategy, MaskStrategy::Full | MaskStrategy::Column) {
            return Err(InvalidInput);
        }
        if map.rows() < self.element.map.rows() || map.cols() < self.element.map.cols() {
            return Err(InvalidInput);
        }
        let mut alive = Vec::new();
        if strategy == MaskStrategy::Full {
            let res = map.res().value;
            let (cr, cc) = (self.element.cen_row, self.element.cen_col);
            alive = self.windows(map, |r, c| ((cc + c) as f64 * res, (cr + r) as f64 * res));
        }
        Ok(Cellmap::from_alive_cells(*map.res(), &alive, false))
    }

    /// The element's result at every window position, each placed at the window's
    /// lower-left cell. Refused without a strategy, for a row strategy on a map narrower
    /// than the element and for a column strategy on a map lower than it; only
    /// [`MaskStrategy::Full`] slides the element, the others give an empty map.
    pub fn reduce(&self, map: &Cellmap, strategy: MaskStrategy) -> Result<Cellmap, InvalidInput> {
        let s = strategy as u32;
        if s == 0
            || (s.wrapping_sub(1) & !2 == 0 && map.cols() < self.element.map.cols())
            || (s.wrapping_sub(2) & !2 == 0 && map.rows() < self.element.map.rows())
        {
            return Err(InvalidInput);
        }
        let mut alive = Vec::new();
        if strategy == MaskStrategy::Full {
            if map.rows() < self.element.map.rows() {
                return Err(InvalidInput);
            }
            let res = map.res().value;
            alive = self.windows(map, |r, c| (c as i32 as f64 * res, r as i32 as f64 * res));
        }
        Ok(Cellmap::from_alive_cells(*map.res(), &alive, false))
    }

    /// Whether every cell of `other` matches the element's cell at the same place or one of
    /// its neighbours below, left, above, right, lower-left or upper-right. A mismatch on
    /// the element's top row or right column, past those neighbours, fails.
    pub fn is_almost_same(&self, other: &Cellmap) -> bool {
        let map = &self.element.map;
        let rows = map.rows();
        let cols = map.cols();
        let cells = map.cells();
        let at = |r: u32, c: u32| cells[(r * cols + c) as usize];
        for r in 0..rows {
            for c in 0..cols {
                let o = other.cells()[(r * other.cols() + c) as usize];
                if o == at(r, c) {
                    continue;
                }
                if r != 0 && o == at(r - 1, c) {
                    continue;
                }
                if c != 0 && o == at(r, c - 1) {
                    continue;
                }
                if r != rows - 1 && o == at(r + 1, c) {
                    continue;
                }
                if c != cols - 1 && o == at(r, c + 1) {
                    continue;
                }
                if r != 0 && c != 0 && o == at(r - 1, c - 1) {
                    continue;
                }
                if r == rows - 1 || c == cols - 1 {
                    return false;
                }
                if o != at(r + 1, c + 1) {
                    return false;
                }
            }
        }
        true
    }

    /// Whether the maps are the same size and some cell is filled in both.
    pub fn overlaping(&self, other: &Cellmap) -> bool {
        let map = &self.element.map;
        if map.rows() != other.rows() || map.cols() != other.cols() {
            return false;
        }
        other
            .cells()
            .iter()
            .zip(map.cells())
            .any(|(a, b)| a.0 != 0 && b.0 != 0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cellmap::{MapStrategy, Resolution};

    fn op(rows: u32, cols: u32) -> StructuringElementOperation {
        let res = Resolution::new(1.0, MapStrategy::Ceil, 0);
        let se =
            StructuringElement::new(Cellmap::with_size(res, rows, cols, 1), rows / 2, cols / 2);
        StructuringElementOperation::new(
            se,
            Box::new(|m, s| Cell(m.0 & s.0)),
            Box::new(|a, v| Cell(a.0 + v.0)),
        )
    }

    #[test]
    fn diff_counts_filled_cells_under_each_window() {
        let res = Resolution::new(1.0, MapStrategy::Ceil, 0);
        let mut map = Cellmap::with_size(res, 4, 4, 0);
        *map.get_cell_mut(1, 1) = Cell(1);
        let out = op(3, 3).diff(&map, MaskStrategy::Full).unwrap();
        // Windows at rows and columns 0..=1, results placed at their centres 1..=2.
        assert_eq!(
            (out.rows(), out.cols(), out.min_x_loc(), out.min_y_loc()),
            (2, 2, 1, 1)
        );
        assert!(out.cells().iter().all(|c| c.0 == 1));
        assert!(op(3, 3).diff(&map, MaskStrategy::Row).is_err());
    }

    #[test]
    fn near_matches_allow_a_one_cell_shift() {
        let res = Resolution::new(1.0, MapStrategy::Ceil, 0);
        let mut se_map = Cellmap::with_size(res, 3, 3, 0);
        *se_map.get_cell_mut(1, 1) = Cell(1);
        let o = StructuringElementOperation::new(
            StructuringElement::new(se_map, 1, 1),
            Box::new(|m, _| m),
            Box::new(|a, _| a),
        );
        let mut shifted = Cellmap::with_size(res, 3, 3, 0);
        *shifted.get_cell_mut(1, 2) = Cell(1);
        assert!(o.is_almost_same(&shifted));
        let mut far = Cellmap::with_size(res, 3, 3, 0);
        *far.get_cell_mut(0, 2) = Cell(1);
        assert!(!o.is_almost_same(&far));
    }
}
