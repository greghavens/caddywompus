//! Cell maps: a rectangular grid of 64-bit cells laid over a region of the sheet.
//!
//! A cell map keeps the region it covers (its lower-left corner and its extent along x and y),
//! the cell size it was built with and how a length is turned into a whole number of cells. Row
//! 0 is the bottom row and column 0 the left column; cells are stored row after row. A cell's
//! 64 bits are flags the caller gives meaning to; the top byte doubles as a counter in heat maps.
//!
//! The automatic dimensioning engine draws views onto cell maps to find their closed outlines,
//! repeated sections and symmetry; view nesting uses them to find free room on the sheet.

/// One cell: 64 flag bits.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Cell(pub u64);

impl Cell {
    /// The cell with every bit set.
    pub const ONE: Cell = Cell(u64::MAX);

    /// Whether every bit is set.
    pub fn all(self) -> bool {
        self.0 == u64::MAX
    }

    /// Whether any bit is set.
    pub fn any(self) -> bool {
        self.0 != 0
    }

    /// Whether no bit is set.
    pub fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Clears every bit.
    pub fn reset(&mut self) {
        self.0 = 0;
    }

    /// Sets or clears one bit. Bits past 63 do nothing.
    pub fn set(&mut self, bit: u8, on: bool) {
        if bit < 64 {
            if on {
                self.0 |= 1 << bit;
            } else {
                self.0 &= !(1 << bit);
            }
        }
    }

    /// Whether one bit is set. Bits past 63 read as clear.
    pub fn test(self, bit: u8) -> bool {
        bit < 64 && (self.0 >> bit) & 1 != 0
    }

    /// The raw value.
    pub fn val(self) -> u64 {
        self.0
    }
}

impl std::ops::BitAndAssign for Cell {
    fn bitand_assign(&mut self, rhs: Cell) {
        self.0 &= rhs.0;
    }
}

impl std::ops::BitOrAssign for Cell {
    fn bitor_assign(&mut self, rhs: Cell) {
        self.0 |= rhs.0;
    }
}

/// A cell value at a point of the sheet, used to build a cell map.
#[derive(Clone, Copy, Debug, Default)]
pub struct AliveCell {
    /// The cell value.
    pub cell: Cell,
    /// Sheet x.
    pub x: f64,
    /// Sheet y.
    pub y: f64,
}

impl AliveCell {
    /// A cell value at a point.
    pub fn new(x: f64, y: f64, value: u64) -> AliveCell {
        AliveCell {
            cell: Cell(value),
            x,
            y,
        }
    }

    /// Distance between the two points.
    pub fn dist(&self, other: &AliveCell) -> f64 {
        ((self.y - other.y) * (self.y - other.y) + (self.x - other.x) * (self.x - other.x)).sqrt()
    }
}

impl PartialEq for AliveCell {
    /// Same value, and positions within 1e-6.
    fn eq(&self, other: &AliveCell) -> bool {
        self.cell == other.cell
            && (self.x - other.x).abs() <= 1e-6
            && (self.y - other.y).abs() <= 1e-6
    }
}

impl AliveCell {
    /// Ordering by x, then y, then value.
    pub fn less(&self, other: &AliveCell) -> bool {
        if self.x < other.x {
            return true;
        }
        if other.x < self.x || self.x != other.x {
            return false;
        }
        if self.y < other.y {
            return true;
        }
        if other.y < self.y || self.y != other.y {
            return false;
        }
        self.cell.0 < other.cell.0
    }
}

/// How a length is turned into a whole number of cells.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MapStrategy {
    /// To the nearest cell, halves away from zero.
    Round,
    /// Up.
    #[default]
    Ceil,
    /// Down.
    Floor,
}

/// The cell size and rounding a cell map is built with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Resolution {
    /// Cell size (sheet length of one cell).
    pub value: f64,
    /// Rounding of lengths to cells.
    pub map_strategy: MapStrategy,
    /// How a region's box is taken (kept with the resolution).
    pub bbox_strategy: i32,
}

impl Resolution {
    /// A resolution.
    pub fn new(value: f64, map_strategy: MapStrategy, bbox_strategy: i32) -> Resolution {
        Resolution {
            value,
            map_strategy,
            bbox_strategy,
        }
    }

    /// A length as a whole number of cells.
    pub fn apply(&self, length: f64) -> i32 {
        let cells = length / self.value;
        (match self.map_strategy {
            MapStrategy::Round => cells.round(),
            MapStrategy::Ceil => cells.ceil(),
            MapStrategy::Floor => cells.floor(),
        }) as i32
    }
}

/// How fine a cell map is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CellSize {
    /// 1024 cells along the longer side.
    Fine,
    /// 512 cells along the longer side.
    #[default]
    Optimal,
    /// 256 cells along the longer side.
    Coarse,
}

impl CellSize {
    /// Cells along the longer side.
    pub fn cells(self) -> f64 {
        match self {
            CellSize::Fine => 1024.0,
            CellSize::Optimal => 512.0,
            CellSize::Coarse => 256.0,
        }
    }
}

/// A box given as `[[min x, min y], [max x, max y]]`.
pub type Extents = [[f64; 2]; 2];

/// The cell size that lays the given number of cells along the longer side of a box.
pub fn calculate_resolution(extents: &Extents, size: CellSize) -> f64 {
    let w = (extents[1][0] - extents[0][0]).abs();
    let h = (extents[1][1] - extents[0][1]).abs();
    let longer = if h < w { w } else { h };
    longer / size.cells()
}

/// The cell size for a set of boxes: taken from the largest-area box (the first of equal ones)
/// when `largest` is set, otherwise from the box around all of them. No boxes give 0.
pub fn calculate_resolution_of(boxes: &[Extents], largest: bool, size: CellSize) -> f64 {
    let Some(first) = boxes.first() else {
        return 0.0;
    };
    let (min, max) = if largest {
        let area = |b: &Extents| (b[1][1] - b[0][1]) * (b[1][0] - b[0][0]);
        let mut best = first;
        for b in &boxes[1..] {
            if area(best) < area(b) {
                best = b;
            }
        }
        (best[0], best[1])
    } else {
        let mut min = first[0];
        let mut max = first[1];
        for b in &boxes[1..] {
            if b[0][0] < min[0] {
                min[0] = b[0][0];
            }
            if b[0][1] < min[1] {
                min[1] = b[0][1];
            }
            if max[0] < b[1][0] {
                max[0] = b[1][0];
            }
            if max[1] < b[1][1] {
                max[1] = b[1][1];
            }
        }
        (min, max)
    };
    let w = (max[0] - min[0]).abs();
    let h = (max[1] - min[1]).abs();
    let longer = if h < w { w } else { h };
    longer / size.cells()
}

/// Sides of a cell map, combined as a bit set.
pub mod side {
    /// The right side.
    pub const RIGHT: u8 = 0x02;
    /// The left side.
    pub const LEFT: u8 = 0x04;
    /// The top side.
    pub const TOP: u8 = 0x08;
    /// The bottom side.
    pub const BOTTOM: u8 = 0x10;
    /// All four sides.
    pub const ALL: u8 = 0x1e;
}

/// The corner a search starts from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NestCorner {
    /// Upper left.
    UpperLeft = 0,
    /// Upper right.
    UpperRight = 1,
    /// Lower left.
    LowerLeft = 2,
    /// Lower right.
    LowerRight = 3,
}

/// The order a search walks the cells in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NestDirection {
    /// Row after row.
    Horizontal = 0,
    /// Column after column.
    Vertical = 1,
}

/// The two cell maps of a logical operation differ in size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SizeMismatch;

/// A grid of cells over a region of the sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct Cellmap {
    res: Resolution,
    rows: u32,
    cols: u32,
    first_col: i32,
    first_row: i32,
    min_x: f64,
    min_y: f64,
    x_length: f64,
    y_length: f64,
    cells: Vec<Cell>,
}

/// The most cells a map built from points may have.
const MAX_CELLS: u64 = 4_000_000_000;

impl Cellmap {
    /// An empty map with the given resolution.
    pub fn empty(res: Resolution) -> Cellmap {
        Cellmap {
            res,
            rows: 0,
            cols: 0,
            first_col: 0,
            first_row: 0,
            min_x: 0.0,
            min_y: 0.0,
            x_length: 0.0,
            y_length: 0.0,
            cells: Vec::new(),
        }
    }

    /// A map of the same size and region as `other` with every cell set to `value`.
    pub fn like(other: &Cellmap, value: u64) -> Cellmap {
        let mut map = other.clone();
        map.cells.iter_mut().for_each(|c| *c = Cell(value));
        map
    }

    /// The map covering the given points, each point's value or-ed into its cell. With
    /// `heat` set, every non-empty point also counts up the top byte of its cell (to 255).
    pub fn from_alive_cells(res: Resolution, alive: &[AliveCell], heat: bool) -> Cellmap {
        let mut map = Cellmap::empty(res);
        map.create_cellmap_from_alive_cells(alive, heat);
        map
    }

    /// A map of `rows` by `cols` cells over the given region, every cell set to `value`.
    #[allow(clippy::too_many_arguments)]
    pub fn with_region(
        res: Resolution,
        rows: u32,
        cols: u32,
        first_col: i32,
        first_row: i32,
        min_x: f64,
        min_y: f64,
        x_length: f64,
        y_length: f64,
        value: u64,
    ) -> Cellmap {
        Cellmap {
            res,
            rows,
            cols,
            first_col,
            first_row,
            min_x,
            min_y,
            x_length,
            y_length,
            cells: vec![Cell(value); rows as usize * cols as usize],
        }
    }

    /// A map of `rows` by `cols` cells whose lower-left cell is cell (`first_col`,
    /// `first_row`) of the sheet, every cell set to `value`.
    pub fn with_cells(
        res: Resolution,
        rows: u32,
        cols: u32,
        first_col: i32,
        first_row: i32,
        value: u64,
    ) -> Cellmap {
        let r = res.value;
        Cellmap {
            res,
            rows,
            cols,
            first_col,
            first_row,
            min_x: first_col as f64 * r,
            min_y: first_row as f64 * r,
            x_length: cols.wrapping_sub(1) as f64 * r,
            y_length: rows.wrapping_sub(1) as f64 * r,
            cells: vec![Cell(value); cols as usize * rows as usize],
        }
    }

    /// A map of `rows` by `cols` cells at the sheet origin, every cell set to `value`.
    pub fn with_size(res: Resolution, rows: u32, cols: u32, value: u64) -> Cellmap {
        Cellmap::with_cells(res, rows, cols, 0, 0, value)
    }

    /// The map over the region with the given lower-left corner and extents, every cell set
    /// to `value`.
    pub fn over(
        res: Resolution,
        min_x: f64,
        min_y: f64,
        x_length: f64,
        y_length: f64,
        value: u64,
    ) -> Cellmap {
        let first_row = res.apply(min_y);
        let first_col = res.apply(min_x);
        let cols = (res.apply(x_length.abs()) + 1) as u32;
        let rows = (res.apply(y_length.abs()) + 1) as u32;
        Cellmap {
            res,
            rows,
            cols,
            first_col,
            first_row,
            min_x,
            min_y,
            x_length,
            y_length,
            cells: vec![Cell(value); rows as usize * cols as usize],
        }
    }

    fn create_cellmap_from_alive_cells(&mut self, alive: &[AliveCell], heat: bool) {
        self.cells.clear();
        if alive.is_empty() {
            self.reset();
            return;
        }
        // The first smallest and the last largest, as a min-max search finds them.
        let (mut min_x, mut max_x, mut min_y, mut max_y) = (0, 0, 0, 0);
        for (i, a) in alive.iter().enumerate() {
            if a.x < alive[min_x].x {
                min_x = i;
            }
            if alive[max_x].x <= a.x {
                max_x = i;
            }
            if a.y < alive[min_y].y {
                min_y = i;
            }
            if alive[max_y].y <= a.y {
                max_y = i;
            }
        }
        self.min_x = alive[min_x].x;
        self.min_y = alive[min_y].y;
        self.x_length = (alive[max_x].x - alive[min_x].x).abs();
        self.y_length = (alive[max_y].y - alive[min_y].y).abs();
        self.first_col = self.res.apply(self.min_x);
        self.first_row = self.res.apply(self.min_y);
        self.rows = (self.res.apply(self.y_length) + 1) as u32;
        self.cols = (self.res.apply(self.x_length) + 1) as u32;
        if self.rows as u64 * self.cols as u64 > MAX_CELLS {
            self.reset();
            return;
        }
        self.cells = vec![Cell(0); self.rows as usize * self.cols as usize];
        for a in alive {
            let row = self.res.apply(a.y - self.min_y);
            let col = self.res.apply(a.x - self.min_x);
            let index = (row.wrapping_mul(self.cols as i32).wrapping_add(col)) as u32 as usize;
            let Some(cell) = self.cells.get_mut(index) else {
                continue;
            };
            if heat && a.cell.0 != 0 {
                let count = (cell.0 >> 56) as u8;
                if count != 0xff {
                    cell.0 = ((count + 1) as u64) << 56 | cell.0 & 0x00ff_ffff_ffff_ffff;
                }
            }
            cell.0 |= a.cell.0;
        }
    }

    /// Empties the map: no cells, a zero region.
    pub fn reset(&mut self) {
        self.rows = 0;
        self.cols = 0;
        self.first_col = 0;
        self.first_row = 0;
        self.min_x = 0.0;
        self.min_y = 0.0;
        self.x_length = 0.0;
        self.y_length = 0.0;
        self.cells.clear();
    }

    /// The resolution.
    pub fn res(&self) -> &Resolution {
        &self.res
    }

    /// Number of rows.
    pub fn rows(&self) -> u32 {
        self.rows
    }

    /// Number of columns.
    pub fn cols(&self) -> u32 {
        self.cols
    }

    /// Number of cells.
    pub fn num_cells(&self) -> u32 {
        self.cells.len() as u32
    }

    /// The cells, row after row from the bottom.
    pub fn cells(&self) -> &[Cell] {
        &self.cells
    }

    /// The cells, mutable.
    pub fn cells_mut(&mut self) -> &mut [Cell] {
        &mut self.cells
    }

    /// The cell at a storage index.
    pub fn cell(&self, index: u32) -> Cell {
        self.cells[index as usize]
    }

    /// The cell at a storage index, mutable.
    pub fn cell_mut(&mut self, index: u32) -> &mut Cell {
        &mut self.cells[index as usize]
    }

    /// The cell at a row and column.
    pub fn get_cell(&self, row: u32, col: u32) -> Cell {
        self.cells[self.index(row, col) as usize]
    }

    /// The cell at a row and column, mutable.
    pub fn get_cell_mut(&mut self, row: u32, col: u32) -> &mut Cell {
        let i = self.index(row, col) as usize;
        &mut self.cells[i]
    }

    /// The storage index of a row and column.
    pub fn index(&self, row: u32, col: u32) -> u32 {
        col.wrapping_add(row.wrapping_mul(self.cols))
    }

    /// The row and column of a storage index.
    pub fn loc(&self, index: u32) -> (u32, u32) {
        (index / self.cols, index % self.cols)
    }

    /// The sheet point of a cell (its lower-left corner, spacing the extents evenly).
    pub fn cell_loc(&self, row: u32, col: u32) -> (f64, f64) {
        let x = if self.cols < 2 {
            self.min_x
        } else {
            (self.x_length / (self.cols - 1) as f64) * col as f64 + self.min_x
        };
        let y = if self.rows < 2 {
            self.min_y
        } else {
            (self.y_length / (self.rows - 1) as f64) * row as f64 + self.min_y
        };
        (x, y)
    }

    /// The first column index (always 0).
    pub fn first_col_index(&self) -> u32 {
        0
    }

    /// The last column index.
    pub fn last_col_index(&self) -> u32 {
        self.cols.wrapping_sub(1)
    }

    /// The last row index.
    pub fn last_row_index(&self) -> u32 {
        self.rows.wrapping_sub(1)
    }

    /// The sheet cell column of the map's first column.
    pub fn min_x_loc(&self) -> i32 {
        self.first_col
    }

    /// Moves the map so its first column is sheet cell column `col`.
    pub fn set_min_x_loc(&mut self, col: i32) {
        let old = self.first_col;
        self.first_col = col;
        self.min_x += (col - old) as f64 * self.res.value;
    }

    /// The sheet cell row of the map's first row.
    pub fn min_y_loc(&self) -> i32 {
        self.first_row
    }

    /// Moves the map so its first row is sheet cell row `row`.
    pub fn set_min_y_loc(&mut self, row: i32) {
        let old = self.first_row;
        self.first_row = row;
        self.min_y += (row - old) as f64 * self.res.value;
    }

    /// The sheet cell column just past the map.
    pub fn max_x_loc(&self) -> i32 {
        self.first_col.wrapping_add(self.cols as i32)
    }

    /// The sheet cell row just past the map.
    pub fn max_y_loc(&self) -> i32 {
        self.first_row.wrapping_add(self.rows as i32)
    }

    /// The sheet cell column of the map's middle column.
    pub fn cen_x_loc(&self) -> i32 {
        (self.cols as i32) / 2 + self.first_col
    }

    /// The sheet cell row of the map's middle row.
    pub fn cen_y_loc(&self) -> i32 {
        (self.rows as i32) / 2 + self.first_row
    }

    /// Sheet x of the region's left edge.
    pub fn d_min_x_loc(&self) -> f64 {
        self.min_x
    }

    /// Sheet y of the region's bottom edge.
    pub fn d_min_y_loc(&self) -> f64 {
        self.min_y
    }

    /// Sheet x of the region's right edge.
    pub fn d_max_x_loc(&self) -> f64 {
        self.x_length + self.min_x
    }

    /// Sheet y of the region's top edge.
    pub fn d_max_y_loc(&self) -> f64 {
        self.y_length + self.min_y
    }

    /// The region's extent along x.
    pub fn x_length(&self) -> f64 {
        self.x_length
    }

    /// The region's extent along y.
    pub fn y_length(&self) -> f64 {
        self.y_length
    }

    /// Whether the map has no cells.
    pub fn is_empty(&self) -> bool {
        self.cells.is_empty() || self.rows == 0 || self.cols == 0
    }

    /// Whether every cell is empty.
    pub fn is_blank(&self) -> bool {
        self.cells.iter().all(|c| c.0 == 0)
    }

    /// Whether no cell is empty.
    pub fn is_entirely_filled(&self) -> bool {
        self.cells.iter().all(|c| c.0 != 0)
    }

    /// Turns every non-empty cell into 1.
    pub fn black_and_white(&mut self) {
        for c in &mut self.cells {
            c.0 = (c.0 != 0) as u64;
        }
    }

    /// Empty cells become 1, others empty.
    pub fn invert(&mut self) {
        for c in &mut self.cells {
            if c.0 == 0 {
                c.0 |= 1;
            } else {
                c.0 = 0;
            }
        }
    }

    /// Keeps only the mask's bits in every cell.
    pub fn run_mask(&mut self, mask: Cell) {
        for c in &mut self.cells {
            c.0 &= mask.0;
        }
    }

    /// Empties every cell that has none of the mask's bits.
    pub fn select_mask(&mut self, mask: Cell) {
        for c in &mut self.cells {
            if c.0 & mask.0 == 0 {
                c.0 = 0;
            }
        }
    }

    /// Empties every cell that lacks any of the mask's bits.
    pub fn select_only_if_mask(&mut self, mask: Cell) {
        for c in &mut self.cells {
            if c.0 & mask.0 != mask.0 {
                c.0 = 0;
            }
        }
    }

    /// Runs `f` on every cell.
    pub fn for_each_cell(&mut self, mut f: impl FnMut(&mut Cell)) {
        for c in &mut self.cells {
            f(c);
        }
    }

    /// Number of cells sharing a bit with the mask.
    pub fn num_non_empty_cells(&self, mask: Cell) -> i32 {
        self.cells.iter().filter(|c| c.0 & mask.0 != 0).count() as i32
    }

    /// Number of columns with a cell sharing a bit with the mask. The last column is not
    /// looked at.
    pub fn num_non_empty_columns(&self, mask: Cell) -> i32 {
        if self.is_empty() || self.cols == 1 {
            return 0;
        }
        (0..self.cols - 1)
            .filter(|&c| {
                self.get_col(c)
                    .iter()
                    .any(|&i| self.cells[i].0 & mask.0 != 0)
            })
            .count() as i32
    }

    /// Number of rows with a cell sharing a bit with the mask. The last row is not looked at.
    pub fn num_non_empty_rows(&self, mask: Cell) -> i32 {
        if self.is_empty() || self.rows == 1 {
            return 0;
        }
        (0..self.rows - 1)
            .filter(|&r| {
                self.get_row(r)
                    .iter()
                    .any(|&i| self.cells[i].0 & mask.0 != 0)
            })
            .count() as i32
    }

    /// Storage indices of one row's cells, left to right.
    pub fn get_row(&self, row: u32) -> Vec<usize> {
        let start = (self.cols * row) as usize;
        let end = (self.cols * (row + 1)) as usize;
        (start..end).collect()
    }

    /// Storage indices of one column's cells, bottom to top.
    pub fn get_col(&self, col: u32) -> Vec<usize> {
        (0..self.rows)
            .map(|r| (r * self.cols + col) as usize)
            .collect()
    }

    /// Storage indices of the cells in rows `row_start..row_end` and columns
    /// `col_start..col_end`, row after row.
    pub fn get_cells(
        &self,
        row_start: u32,
        row_end: u32,
        col_start: u32,
        col_end: u32,
    ) -> Vec<usize> {
        let mut out = Vec::new();
        for r in row_start..row_end {
            for c in col_start..col_end {
                out.push((r * self.cols + c) as usize);
            }
        }
        out
    }

    /// Storage indices of a cell and its neighbours: the cell itself, then (from `depth` 1)
    /// the 8 around it, then (past `depth` 1) the 16 two cells away, each only where it lies
    /// inside the map.
    pub fn get_adjecent_cells(&self, row: u32, col: u32, depth: i32) -> Vec<usize> {
        let rows = self.rows;
        let cols = self.cols;
        let mut out = Vec::with_capacity(9);
        let mut push = |r: u32, c: u32| {
            let i = r.wrapping_mul(cols).wrapping_add(c) as usize;
            if i < self.cells.len() {
                out.push(i);
            }
        };
        push(row, col);
        if depth == 0 {
            return out;
        }
        let up1 = row < rows.wrapping_sub(1);
        let up2 = row < rows.wrapping_sub(2);
        let right1 = col < cols.wrapping_sub(1);
        let right2 = col < cols.wrapping_sub(2);
        if row != 0 {
            push(row - 1, col);
        }
        if up1 {
            push(row + 1, col);
        }
        if col != 0 {
            push(row, col - 1);
        }
        if right1 {
            push(row, col + 1);
        }
        if row != 0 && col != 0 {
            push(row - 1, col - 1);
        }
        if up1 && right1 {
            push(row + 1, col + 1);
        }
        if row != 0 && right1 {
            push(row - 1, col + 1);
        }
        if up1 && col != 0 {
            push(row + 1, col - 1);
        }
        if depth == 1 {
            return out;
        }
        if row > 1 {
            push(row - 2, col);
        }
        if up2 {
            push(row + 2, col);
        }
        if col > 1 {
            push(row, col - 2);
        }
        if right2 {
            push(row, col + 2);
        }
        if row > 1 && col > 1 {
            push(row - 2, col - 2);
        }
        if up2 && right2 {
            push(row + 2, col + 2);
        }
        if row > 1 && right2 {
            push(row - 2, col + 2);
        }
        if up2 && col > 1 {
            push(row + 2, col - 2);
        }
        if row != 0 && col > 1 {
            push(row - 1, col - 2);
        }
        if up1 && right2 {
            push(row + 1, col + 2);
        }
        if row != 0 && right2 {
            push(row - 1, col + 2);
        }
        if up1 && col > 1 {
            push(row + 1, col - 2);
        }
        if row > 1 && col != 0 {
            push(row - 2, col - 1);
        }
        if up2 && right1 {
            push(row + 2, col + 1);
        }
        if row > 1 && right1 {
            push(row - 2, col + 1);
        }
        if up2 && col != 0 {
            push(row + 2, col - 1);
        }
        out
    }

    /// All non-empty cells as values at their sheet points, row after row.
    pub fn get_alive_cells(&self, out: &mut Vec<AliveCell>) {
        for r in 0..self.rows {
            for c in 0..self.cols {
                let cell = self.cells[(self.cols * r + c) as usize];
                if cell.0 != 0 {
                    let (x, y) = self.cell_loc(r, c);
                    out.push(AliveCell { cell, x, y });
                }
            }
        }
    }

    /// The mean row and column (truncated) of the cells sharing a bit with the mask; (0, 0)
    /// when there are none.
    pub fn get_centroid(&self, mask: Cell) -> (i32, i32) {
        if self.is_empty() {
            return (0, 0);
        }
        let (mut count, mut rows, mut cols) = (0u64, 0u64, 0u64);
        for r in 0..self.rows {
            for c in 0..self.cols {
                if (mask.0 & self.cells[(self.cols * r + c) as usize].0).count_ones() != 0 {
                    cols += c as u64;
                    rows += r as u64;
                    count += 1;
                }
            }
        }
        if count == 0 {
            return (0, 0);
        }
        let n = count as f64;
        (
            (rows as f64 / n) as i64 as i32,
            (cols as f64 / n) as i64 as i32,
        )
    }

    /// The centroid as sheet cell row and column.
    pub fn get_adjusted_centroid(&self, mask: Cell) -> (i32, i32) {
        let (r, c) = self.get_centroid(mask);
        (self.first_row + r, c + self.first_col)
    }

    /// The first cell equal to `value`, searching from a corner in the given order; its row
    /// and column.
    pub fn get_first_cell_location(
        &self,
        value: Cell,
        corner: NestCorner,
        direction: NestDirection,
    ) -> Option<(u32, u32)> {
        let last_row = self.rows as i64 - 1;
        let last_col = self.cols as i64 - 1;
        // (start, end, ascending) for rows and for columns.
        let (row_walk, col_walk) = match corner {
            NestCorner::LowerLeft => ((0, last_row, true), (0, last_col, true)),
            NestCorner::UpperLeft => ((last_row, 0, false), (0, last_col, true)),
            NestCorner::LowerRight => ((0, last_row, true), (last_col, 0, false)),
            NestCorner::UpperRight => ((last_row, 0, false), (last_col, 0, false)),
        };
        let (outer, inner) = match direction {
            NestDirection::Horizontal => (row_walk, col_walk),
            NestDirection::Vertical => (col_walk, row_walk),
        };
        let walk = |(start, end, up): (i64, i64, bool)| {
            let n = if up { end - start + 1 } else { start - end + 1 };
            (0..n.max(0)).map(move |k| if up { start + k } else { start - k })
        };
        for o in walk(outer) {
            for i in walk(inner) {
                let (r, c) = match direction {
                    NestDirection::Horizontal => (o, i),
                    NestDirection::Vertical => (i, o),
                };
                let index = (self.cols as i64 * r + c) as usize;
                if self.cells[index] == value {
                    return Some((r as u32, c as u32));
                }
            }
        }
        None
    }

    /// Marks each empty cell by the room around it. A row pass gives bit 0 to empty cells in
    /// row runs of at most `max_row_run` cells; a column pass then gives bit 1 to the cells
    /// still empty in column runs of at most `max_col_run`. Returns whether a column run of
    /// at least `max_col_run` empty cells was found.
    pub fn get_empty_spaces(&mut self, max_col_run: u32, max_row_run: u32) -> bool {
        let cols = self.cols;
        let rows = self.rows;
        for r in 0..rows {
            let mut run: Vec<(u32, u32)> = Vec::new();
            for c in 0..cols {
                let empty = self.cells[(c + cols * r) as usize].0 == 0;
                if empty && c != cols - 1 {
                    run.push((r, c));
                    continue;
                }
                if c == cols - 1 && empty {
                    run.push((r, c));
                }
                let long = run.len() as u64 > max_row_run as u64;
                for &(rr, cc) in &run {
                    let cell = &mut self.cells[(cols * rr + cc) as usize];
                    cell.0 = if long { cell.0 & !1 } else { cell.0 | 1 };
                }
                run.clear();
            }
        }
        let mut found = false;
        for c in 0..cols {
            let mut run: Vec<(u32, u32)> = Vec::new();
            for r in 0..rows {
                let empty = self.cells[(r * cols + c) as usize].0 == 0;
                if empty && r != rows - 1 {
                    run.push((r, c));
                    continue;
                }
                if r == rows - 1 && empty {
                    run.push((r, c));
                }
                let n = run.len() as u64;
                for &(rr, cc) in &run {
                    if !found && max_col_run as u64 <= n {
                        found = true;
                    }
                    let cell = &mut self.cells[(rr * cols + cc) as usize];
                    cell.0 = if (max_col_run as u64) < n {
                        cell.0 & !2
                    } else {
                        cell.0 | 2
                    };
                }
                run.clear();
            }
        }
        found
    }

    /// A map of where a block of `rows_needed` by `cols_needed` cells can start. Every cell
    /// starts at 3. Bit 0 is cleared on empty cells followed along their row by at least
    /// `cols_needed` more empty cells (the last column never counts), bit 1 likewise up the
    /// column with `rows_needed`, and bit 3 is set where the block's far corner would be a
    /// filled cell. A cell of 0 can take the block.
    pub fn get_fit_cells(&self, rows_needed: u32, cols_needed: u32) -> Cellmap {
        let mut out = Cellmap::like(self, 3);
        let cols = self.cols;
        let rows = self.rows;
        for r in 0..rows {
            let mut run: Vec<(u32, u32)> = Vec::new();
            for c in 0..cols {
                if self.cells[(c + cols * r) as usize].0 == 0 && c != cols - 1 {
                    let i = (r * out.cols + c) as usize;
                    out.cells[i].0 |= 1;
                    if cols_needed as usize <= run.len() {
                        let (br, bc) = run[run.len() - cols_needed as usize];
                        let j = (out.cols * br + bc) as usize;
                        out.cells[j].0 &= !1;
                    }
                    run.push((r, c));
                } else {
                    run.clear();
                }
            }
        }
        for c in 0..cols {
            let mut run: Vec<(u32, u32)> = Vec::new();
            for r in 0..rows {
                if self.cells[(r * cols + c) as usize].0 == 0 && r != rows - 1 {
                    let i = (r * out.cols + c) as usize;
                    out.cells[i].0 |= 2;
                    if rows_needed as usize <= run.len() {
                        let (br, bc) = run[run.len() - rows_needed as usize];
                        let j = (out.cols * br + bc) as usize;
                        out.cells[j].0 &= !2;
                    }
                    run.push((r, c));
                } else {
                    run.clear();
                }
            }
        }
        for r in rows_needed..rows {
            for c in cols_needed..cols {
                if self.cells[(c + cols * r) as usize].0 != 0 {
                    let i = ((r - rows_needed) * out.cols - cols_needed + c) as usize;
                    out.cells[i].0 |= 8;
                }
            }
        }
        out
    }

    /// Mirrors the map: top to bottom when `vertical` is set, otherwise left to right.
    pub fn mirror(&mut self, vertical: bool) {
        let cols = self.cols;
        let rows = self.rows;
        let (row_limit, col_limit) = if vertical {
            (rows >> 1, cols)
        } else {
            (rows, cols >> 1)
        };
        for r in 0..row_limit {
            for c in 0..col_limit {
                let a = (cols * r + c) as usize;
                let b = if vertical {
                    ((!r).wrapping_add(rows) * cols + c) as usize
                } else {
                    (cols * (r + 1) - c - 1) as usize
                };
                self.cells.swap(a, b);
            }
        }
    }

    /// Swaps rows and columns (and the x and y of the region).
    pub fn rotate90(&mut self) {
        let mut out = Cellmap {
            res: self.res,
            rows: self.cols,
            cols: self.rows,
            first_col: self.first_row,
            first_row: self.first_col,
            min_x: self.min_y,
            min_y: self.min_x,
            x_length: self.y_length,
            y_length: self.x_length,
            cells: vec![Cell(0); self.rows as usize * self.cols as usize],
        };
        for r in 0..self.rows {
            for c in 0..self.cols {
                out.cells[(c * out.cols + r) as usize] = self.cells[(self.cols * r + c) as usize];
            }
        }
        *self = out;
    }

    /// Turns the cells about the map's middle by `angle` (radians): the map is first grown by
    /// its larger size on every side, then trimmed of empty rows and columns.
    pub fn rotate(&mut self, angle: f64) {
        let grow = self.rows.max(self.cols);
        self.padd(grow, side::ALL, 0);
        let mut turned = Cellmap::like(self, 0);
        if self.rows != 0 {
            let mid_row = self.rows >> 1;
            let cols = self.cols;
            let mid_col = cols >> 1;
            let (s, c) = angle.sin_cos();
            for r in 0..self.rows {
                let dy = mid_row.wrapping_sub(r) as i32 as f64;
                for col in 0..cols {
                    let dx = mid_col.wrapping_sub(col) as i32 as f64;
                    let nr = ((dx * s + c * dy) as i32).wrapping_add(mid_row as i32);
                    let nc = ((dx * c - s * dy) as i32).wrapping_add(mid_col as i32);
                    if nr > -1 && nc > -1 && nr < self.rows as i32 && nc < cols as i32 {
                        turned.cells[(nr * turned.cols as i32 + nc) as usize] =
                            self.cells[(cols * r + col) as usize];
                    }
                }
            }
        }
        self.cells.copy_from_slice(&turned.cells);
        self.trim(side::ALL);
    }

    /// The part of the map in rows `row_start..row_end` and columns `col_start..col_end`, or
    /// none when the range is reversed or reaches past the map. The part is placed at sheet
    /// cell (first column + `col_end`, first row + `row_end`).
    pub fn slice(
        &self,
        row_start: u32,
        row_end: u32,
        col_start: u32,
        col_end: u32,
    ) -> Option<Cellmap> {
        if row_end < row_start || col_end < col_start || self.rows < row_end || self.cols < col_end
        {
            return None;
        }
        let mut out = Cellmap::with_cells(
            self.res,
            row_end - row_start,
            col_end - col_start,
            self.first_col.wrapping_add(col_end as i32),
            self.first_row.wrapping_add(row_end as i32),
            0,
        );
        for c in col_start..col_end {
            for r in row_start..row_end {
                let i = ((r - row_start) * out.cols - col_start + c) as usize;
                out.cells[i] = self.cells[(r * self.cols + c) as usize];
            }
        }
        Some(out)
    }

    /// Removes the empty rows and columns along the given sides.
    pub fn trim(&mut self, sides: u8) {
        if sides & side::BOTTOM != 0 {
            let n = (0..self.rows)
                .position(|r| {
                    (0..self.cols).any(|c| self.cells[(self.cols * r + c) as usize].0 != 0)
                })
                .map_or(self.rows, |p| p as u32);
            self.negative_padd(n, side::BOTTOM);
        }
        if sides & side::TOP != 0 {
            let n = (0..self.rows)
                .rev()
                .position(|r| {
                    (0..self.cols).any(|c| self.cells[(self.cols * r + c) as usize].0 != 0)
                })
                .map_or(self.rows, |p| p as u32);
            self.negative_padd(n, side::TOP);
        }
        if sides & side::LEFT != 0 {
            let n = (0..self.cols)
                .position(|c| {
                    (0..self.rows).any(|r| self.cells[(self.cols * r + c) as usize].0 != 0)
                })
                .map_or(self.cols, |p| p as u32);
            self.negative_padd(n, side::LEFT);
        }
        if sides & side::RIGHT != 0 {
            let n = (0..self.cols)
                .rev()
                .position(|c| {
                    (0..self.rows).any(|r| self.cells[(self.cols * r + c) as usize].0 != 0)
                })
                .map_or(self.cols, |p| p as u32);
            self.negative_padd(n, side::RIGHT);
        }
    }

    /// Adds `count` rows or columns of `value` along the given sides.
    pub fn padd(&mut self, count: u32, sides: u8, value: u64) {
        let r = self.res.value;
        if sides & side::BOTTOM != 0 {
            let n = (count * self.cols) as usize;
            self.cells.splice(0..0, std::iter::repeat_n(Cell(value), n));
            self.rows += count;
            self.y_length += count as f64 * r;
            self.first_row -= count as i32;
            self.min_y -= count as f64 * r;
        }
        if sides & side::TOP != 0 {
            let n = (count * self.cols) as usize;
            self.cells.extend(std::iter::repeat_n(Cell(value), n));
            self.rows += count;
            self.y_length += count as f64 * r;
        }
        if sides & side::LEFT != 0 {
            self.widen(count, value, true);
            self.cols += count;
            self.x_length += count as f64 * r;
            self.first_col -= count as i32;
            self.min_x -= count as f64 * r;
        }
        if sides & side::RIGHT != 0 {
            self.widen(count, value, false);
            self.cols += count;
            self.x_length += count as f64 * r;
        }
    }

    fn widen(&mut self, count: u32, value: u64, before: bool) {
        let cols = self.cols as usize;
        let mut out = Vec::with_capacity((self.cols + count) as usize * self.rows as usize);
        for row in 0..self.rows as usize {
            let cells = &self.cells[row * cols..(row + 1) * cols];
            if before {
                out.extend(std::iter::repeat_n(Cell(value), count as usize));
            }
            out.extend_from_slice(cells);
            if !before {
                out.extend(std::iter::repeat_n(Cell(value), count as usize));
            }
        }
        self.cells = out;
    }

    fn narrow(&mut self, count: u32, before: bool) {
        let cols = self.cols as usize;
        let count = (count as usize).min(cols);
        let keep = cols - count;
        let mut out = Vec::with_capacity(keep * self.rows as usize);
        for row in 0..self.rows as usize {
            let cells = &self.cells[row * cols..(row + 1) * cols];
            if before {
                out.extend_from_slice(&cells[count..]);
            } else {
                out.extend_from_slice(&cells[..keep]);
            }
        }
        self.cells = out;
    }

    /// Grows the region by `length` along the given sides, adding rows or columns of `value`
    /// as the new extents need.
    pub fn padd_length(&mut self, length: f64, sides: u8, value: u64) {
        let d = length.abs();
        if sides & side::BOTTOM != 0 {
            let need = (self.res.apply(d + self.y_length) + 1) as u32;
            if self.rows < need {
                let add = need - self.rows;
                let n = (add * self.cols) as usize;
                self.cells.splice(0..0, std::iter::repeat_n(Cell(value), n));
                self.rows += add;
            }
            self.y_length += d;
            self.min_y -= d;
            self.first_row = self.res.apply(self.min_y);
        }
        if sides & side::TOP != 0 {
            let need = (self.res.apply(d + self.y_length) + 1) as u32;
            if self.rows < need {
                let add = need - self.rows;
                let n = (add * self.cols) as usize;
                self.cells.extend(std::iter::repeat_n(Cell(value), n));
                self.rows += add;
            }
            self.y_length += d;
        }
        if sides & side::LEFT != 0 {
            let need = (self.res.apply(d + self.x_length) + 1) as u32;
            if self.cols < need {
                let add = need - self.cols;
                self.widen(add, value, true);
                self.cols += add;
            }
            self.x_length += d;
            self.min_x -= d;
            self.first_col = self.res.apply(self.min_x);
        }
        if sides & side::RIGHT != 0 {
            let need = (self.res.apply(d + self.x_length) + 1) as u32;
            if self.cols < need {
                let add = need - self.cols;
                self.widen(add, value, false);
                self.cols += add;
            }
            self.x_length += d;
        }
    }

    /// Removes `count` rows or columns along the given sides. Rows are removed only when the
    /// map has at least `count` of them, columns likewise.
    pub fn negative_padd(&mut self, count: u32, sides: u8) {
        let r = self.res.value;
        if count <= self.rows {
            if sides & side::BOTTOM != 0 {
                self.rows = self.rows.wrapping_sub(count);
                self.y_length -= count as f64 * r;
                let n = count.wrapping_mul(self.cols) as usize;
                self.cells.drain(0..n.min(self.cells.len()));
                self.first_row += count as i32;
                self.min_y += count as f64 * r;
            }
            if sides & side::TOP != 0 {
                self.rows = self.rows.wrapping_sub(count);
                self.y_length -= count as f64 * r;
                let n = count.wrapping_mul(self.cols) as usize;
                let len = self.cells.len().saturating_sub(n);
                self.cells.truncate(len);
            }
        }
        if self.cols < count {
            return;
        }
        if sides & side::LEFT != 0 {
            self.narrow(count, true);
            self.cols = self.cols.saturating_sub(count);
            self.x_length -= count as f64 * r;
            self.first_col += count as i32;
            self.min_x += count as f64 * r;
        }
        if sides & side::RIGHT != 0 {
            self.narrow(count, false);
            self.cols = self.cols.saturating_sub(count);
            self.x_length -= count as f64 * r;
        }
    }

    /// Shrinks the region by `length` (at most its extent) along the given sides, removing
    /// the rows or columns the new extents no longer need.
    pub fn negative_padd_length(&mut self, length: f64, sides: u8) {
        let mut d = length.abs();
        if sides & side::BOTTOM != 0 {
            d = d.min_by_le(self.y_length);
            let need = (self.res.apply(self.y_length - d) + 1) as u32;
            if need < self.rows {
                let n = ((self.rows - need) * self.cols) as usize;
                self.rows = need;
                self.cells.drain(0..n.min(self.cells.len()));
            }
            self.y_length -= d;
            self.min_y += d;
            self.first_row = self.res.apply(self.min_y);
        }
        if sides & side::TOP != 0 {
            d = d.min_by_le(self.y_length);
            let need = (self.res.apply(self.y_length - d) + 1) as u32;
            if need < self.rows {
                let n = ((self.rows - need) * self.cols) as usize;
                self.rows = need;
                let len = self.cells.len().saturating_sub(n);
                self.cells.truncate(len);
            }
            self.y_length -= d;
        }
        if sides & side::LEFT != 0 {
            d = d.min_by_le(self.x_length);
            let need = (self.res.apply(self.x_length - d) + 1) as u32;
            if need < self.cols {
                let n = self.cols - need;
                self.narrow(n, true);
                self.cols -= n;
            }
            self.x_length -= d;
            self.min_x += d;
            self.first_col = self.res.apply(self.min_x);
        }
        if sides & side::RIGHT != 0 {
            let e = d.min_by_le(self.x_length);
            let need = (self.res.apply(self.x_length - e) + 1) as u32;
            if need < self.cols {
                let n = self.cols - need;
                self.narrow(n, false);
                self.cols -= n;
            }
            self.x_length -= e;
        }
    }

    /// Resamples the map to `rows` by `cols` cells over the same corner, each new cell taking
    /// the old cell its position scales back to. Returns false for an empty map.
    pub fn re_size(&mut self, rows: u32, cols: u32) -> bool {
        if self.cells.is_empty() || self.rows == 0 || self.cols == 0 {
            return false;
        }
        let col_scale = cols as f64 / self.cols as f64;
        let row_scale = rows as f64 / self.rows as f64;
        let r = self.res.value;
        let mut out = Cellmap {
            res: self.res,
            rows,
            cols,
            first_col: self.first_col,
            first_row: self.first_row,
            min_x: self.min_x,
            min_y: self.min_y,
            x_length: cols.wrapping_sub(self.cols) as f64 * r + self.x_length,
            y_length: rows.wrapping_sub(self.rows) as f64 * r + self.y_length,
            cells: vec![Cell(0); cols as usize * rows as usize],
        };
        for nr in 0..rows {
            let or = (nr as f64 / row_scale) as i64 as i32;
            for nc in 0..cols {
                let oc = (nc as f64 / col_scale) as i64 as i32;
                let i = (oc + or * self.cols as i32) as u32 as usize;
                out.cells[(nr * cols + nc) as usize] = self.cells[i];
            }
        }
        *self = out;
        true
    }

    /// Scales the region by `sx` along x and `sy` along y, resampling the cells. Returns false
    /// for an empty map.
    pub fn re_size_by(&mut self, sx: f64, sy: f64) -> bool {
        if self.is_empty() {
            return false;
        }
        let x_length = self.x_length;
        let y_length = self.y_length;
        let mut out = Cellmap::over(
            self.res,
            self.min_x,
            self.min_y,
            x_length * sx.abs(),
            y_length * sy.abs(),
            0,
        );
        for nr in 0..out.rows {
            for nc in 0..out.cols {
                let (x, y) = out.cell_loc(nr, nc);
                let dx = (x - out.min_x).abs() / sx.abs();
                let dy = (y - out.min_y).abs() / sy.abs();
                let dx = clamp_up(dx, x_length);
                let dy = clamp_up(dy, y_length);
                let row = self.res.apply(dy);
                let col = self.res.apply(dx);
                let i = (row.wrapping_mul(self.cols as i32).wrapping_add(col)) as u32 as usize;
                let oc = out.cols;
                out.cells[(nr * oc + nc) as usize] = self.cells[i];
            }
        }
        *self = out;
        true
    }

    /// Scales the region by `s` along both axes.
    pub fn re_size_uniform(&mut self, s: f64) -> bool {
        self.re_size_by(s, s)
    }

    /// The logical "and" of two maps of the same size. As built, it holds when the maps have
    /// no rows or no columns.
    pub fn and(&self, other: &Cellmap) -> Result<bool, SizeMismatch> {
        if self.rows != other.rows || self.cols != other.cols {
            return Err(SizeMismatch);
        }
        Ok(self.rows == 0 || self.cols == 0)
    }

    /// The logical "or" of two maps of the same size. As built, it holds when the maps have
    /// rows and columns.
    pub fn or(&self, other: &Cellmap) -> Result<bool, SizeMismatch> {
        if self.rows != other.rows || self.cols != other.cols {
            return Err(SizeMismatch);
        }
        Ok(!(self.rows == 0 || self.cols == 0))
    }
}

/// `value`, raised to 0 when negative and lowered to `limit` when above it.
fn clamp_up(value: f64, limit: f64) -> f64 {
    let mut v = if 0.0 <= value { value } else { 0.0 };
    if limit < value {
        v = limit;
    }
    v
}

trait MinByLe {
    fn min_by_le(self, other: f64) -> f64;
}

impl MinByLe for f64 {
    /// `self` when it is at most `other`, otherwise `other`.
    fn min_by_le(self, other: f64) -> f64 {
        if self <= other { self } else { other }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn res(v: f64) -> Resolution {
        Resolution::new(v, MapStrategy::Ceil, 0)
    }

    #[test]
    fn alive_cells_fill_the_cells_under_them() {
        let pts = [
            AliveCell::new(0.0, 0.0, 1),
            AliveCell::new(2.0, 1.0, 4),
            AliveCell::new(2.0, 1.0, 2),
        ];
        let map = Cellmap::from_alive_cells(res(1.0), &pts, false);
        assert_eq!((map.rows(), map.cols()), (2, 3));
        assert_eq!(map.get_cell(0, 0), Cell(1));
        assert_eq!(map.get_cell(1, 2), Cell(6));
        let heat = Cellmap::from_alive_cells(res(1.0), &pts, true);
        assert_eq!(heat.get_cell(1, 2).0 >> 56, 2);
    }

    #[test]
    fn padding_and_trimming_round_trip() {
        let mut map = Cellmap::with_size(res(1.0), 2, 2, 1);
        map.padd(3, side::ALL, 0);
        assert_eq!(
            (map.rows(), map.cols(), map.min_x_loc(), map.min_y_loc()),
            (8, 8, -3, -3)
        );
        map.trim(side::ALL);
        assert_eq!(
            (map.rows(), map.cols(), map.min_x_loc(), map.min_y_loc()),
            (2, 2, 0, 0)
        );
        assert!(map.is_entirely_filled());
    }

    #[test]
    fn first_cell_follows_corner_and_direction() {
        let mut map = Cellmap::with_size(res(1.0), 3, 3, 1);
        *map.get_cell_mut(0, 2) = Cell(0);
        *map.get_cell_mut(2, 0) = Cell(0);
        let z = Cell(0);
        assert_eq!(
            map.get_first_cell_location(z, NestCorner::UpperLeft, NestDirection::Horizontal),
            Some((2, 0))
        );
        assert_eq!(
            map.get_first_cell_location(z, NestCorner::LowerRight, NestDirection::Vertical),
            Some((0, 2))
        );
        assert_eq!(
            map.get_first_cell_location(Cell(7), NestCorner::LowerLeft, NestDirection::Horizontal),
            None
        );
    }

    #[test]
    fn fit_cells_need_room_along_row_and_column_and_a_free_far_corner() {
        let mut map = Cellmap::with_size(res(1.0), 6, 6, 0);
        *map.get_cell_mut(3, 3) = Cell(1);
        let fit = map.get_fit_cells(2, 2);
        assert_eq!(fit.get_cell(0, 0), Cell(0));
        assert_ne!(fit.get_cell(1, 1).0 & 8, 0);
        assert_ne!(fit.get_cell(0, 4).0 & 1, 0);
    }

    #[test]
    fn rotate90_swaps_rows_and_columns() {
        let mut map = Cellmap::with_size(res(1.0), 2, 3, 0);
        *map.get_cell_mut(0, 2) = Cell(5);
        map.rotate90();
        assert_eq!((map.rows(), map.cols()), (3, 2));
        assert_eq!(map.get_cell(2, 0), Cell(5));
    }
}
