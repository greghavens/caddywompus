//! Operations on whole cell maps: lining two maps up, comparing, merging, filling, isolating
//! outlines, projecting, and polar wrapping.

use crate::cellmap::{AliveCell, Cell, Cellmap, Extents, side};

/// Why an operation on cell maps did not run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CellmapError {
    /// A map was missing, had no cells, or the maps could not be lined up.
    Empty = 1,
    /// An argument was out of range.
    Invalid = 3,
}

/// Result of an operation on cell maps.
pub type CellmapResult<T> = Result<T, CellmapError>;

fn check(map: &Cellmap) -> CellmapResult<()> {
    if map.is_empty() {
        Err(CellmapError::Empty)
    } else {
        Ok(())
    }
}

/// Adds a point value to a list.
pub fn add_alive_cell(cells: &mut Vec<AliveCell>, x: f64, y: f64, value: u64) {
    cells.push(AliveCell::new(x, y, value));
}

/// Whether the maps cover the same columns with the same number of rows (rows are not
/// compared by position).
fn same_span(a: &Cellmap, b: &Cellmap) -> bool {
    a.min_x_loc() == b.min_x_loc()
        && a.min_x_loc().wrapping_add(a.cols() as i32)
            == b.min_x_loc().wrapping_add(b.cols() as i32)
        && a.rows() == b.rows()
        && a.cols() == b.cols()
}

/// Whether some cell is filled in both maps. The maps must cover the same columns with the
/// same size.
pub fn is_overlapping(a: &Cellmap, b: &Cellmap) -> CellmapResult<bool> {
    check(a)?;
    check(b)?;
    if !same_span(a, b) {
        return Err(CellmapError::Empty);
    }
    Ok(a.cells()
        .iter()
        .zip(b.cells())
        .any(|(x, y)| x.0 != 0 && y.0 != 0))
}

/// Moves `b` so its middle cell lies on the middle cell of `a`.
pub fn make_center_same(a: &Cellmap, b: &mut Cellmap) -> CellmapResult<()> {
    check(a)?;
    check(b)?;
    let col = a.min_x_loc() + ((a.cols() as i32) / 2 - (b.cols() as i32) / 2);
    b.set_min_x_loc(col);
    let row = a.min_y_loc() + ((a.rows() as i32) / 2 - (b.rows() as i32) / 2);
    b.set_min_y_loc(row);
    Ok(())
}

/// Grows both maps to the region around both, so cell (r, c) is the same place in each.
/// Fails when the grown maps still differ in size.
pub fn make_origin_same(a: &mut Cellmap, b: &mut Cellmap) -> CellmapResult<()> {
    check(a)?;
    check(b)?;
    let min_x = if a.d_min_x_loc() <= b.d_min_x_loc() {
        a.d_min_x_loc()
    } else {
        b.d_min_x_loc()
    };
    let min_y = if a.d_min_y_loc() <= b.d_min_y_loc() {
        a.d_min_y_loc()
    } else {
        b.d_min_y_loc()
    };
    let a_max_x = a.d_min_x_loc() + a.x_length();
    let a_max_y = a.d_min_y_loc() + a.y_length();
    let mut max_x = b.d_min_x_loc() + b.x_length();
    let mut max_y = b.d_min_y_loc() + b.y_length();
    if max_x <= a_max_x {
        max_x = a_max_x;
    }
    if max_y <= a_max_y {
        max_y = a_max_y;
    }
    for map in [&mut *a, &mut *b] {
        map.padd_length(map.d_min_x_loc() - min_x, side::LEFT, 0);
        let right = max_x - (map.x_length() + map.d_min_x_loc());
        map.padd_length(right, side::RIGHT, 0);
        map.padd_length(map.d_min_y_loc() - min_y, side::BOTTOM, 0);
        let top = max_y - (map.y_length() + map.d_min_y_loc());
        map.padd_length(top, side::TOP, 0);
    }
    if same_span(a, b) {
        Ok(())
    } else {
        Err(CellmapError::Empty)
    }
}

/// The map with rows and columns swapped, placed at sheet cell (first column, first row less
/// the column count).
pub fn transpose(map: &Cellmap) -> CellmapResult<Cellmap> {
    check(map)?;
    let mut out = Cellmap::with_cells(
        *map.res(),
        map.cols(),
        map.rows(),
        map.min_x_loc(),
        map.min_y_loc().wrapping_sub(map.cols() as i32),
        0,
    );
    let oc = out.cols();
    for r in 0..map.rows() {
        for c in 0..map.cols() {
            out.cells_mut()[(c * oc + r) as usize] = map.get_cell(r, c);
        }
    }
    Ok(out)
}

/// First and last filled positions along a line of cells (0 for each when the line has none).
fn ends(n: u32, filled: impl Fn(u32) -> bool) -> (u32, u32) {
    let first = (0..n).find(|&i| filled(i)).unwrap_or(0);
    let last = (0..n).rev().find(|&i| filled(i)).unwrap_or(0);
    (first, last)
}

/// Or-s `value` into every cell of each column from its first to its last filled cell (an
/// empty column marks its bottom cell).
pub fn fill_convex_cellmap_column(map: &mut Cellmap, value: Cell) -> CellmapResult<()> {
    check(map)?;
    for c in 0..map.cols() {
        let (first, last) = ends(map.rows(), |r| map.get_cell(r, c).0 != 0);
        for r in first..=last {
            map.get_cell_mut(r, c).0 |= value.0;
        }
    }
    Ok(())
}

/// Or-s `value` into every cell of each row from its first to its last filled cell (an empty
/// row marks its left cell).
pub fn fill_convex_cellmap_row(map: &mut Cellmap, value: Cell) -> CellmapResult<()> {
    check(map)?;
    for r in 0..map.rows() {
        let (first, last) = ends(map.cols(), |c| map.get_cell(r, c).0 != 0);
        for c in first..=last {
            map.get_cell_mut(r, c).0 |= value.0;
        }
    }
    Ok(())
}

/// Empties every cell of each column between its first and last filled cells.
pub fn isolate_edge_cells_in_column(map: &mut Cellmap) -> CellmapResult<()> {
    check(map)?;
    for c in 0..map.cols() {
        let (first, last) = ends(map.rows(), |r| map.get_cell(r, c).0 != 0);
        for r in first + 1..last {
            *map.get_cell_mut(r, c) = Cell(0);
        }
    }
    Ok(())
}

/// Empties every cell of each row between its first and last filled cells.
pub fn isolate_edge_cells_in_row(map: &mut Cellmap) -> CellmapResult<()> {
    check(map)?;
    for r in 0..map.rows() {
        let (first, last) = ends(map.cols(), |c| map.get_cell(r, c).0 != 0);
        for c in first + 1..last {
            *map.get_cell_mut(r, c) = Cell(0);
        }
    }
    Ok(())
}

/// Bit 63 of a cell: inside along its row.
const ROW_SPAN: u64 = 0x8000_0000_0000_0000;
/// Bit 62 of a cell: inside along its column.
const COL_SPAN: u64 = 0x4000_0000_0000_0000;

/// Marks the inside of a convex outline: each cell lying between filled cells both along its
/// row and along its column gets bits 63 and 62.
pub fn fill_convex_cellmap(map: &mut Cellmap) -> CellmapResult<()> {
    check(map)?;
    let mut rows = map.clone();
    fill_convex_cellmap_row(&mut rows, Cell(ROW_SPAN))?;
    let mut cols = map.clone();
    fill_convex_cellmap_column(&mut cols, Cell(COL_SPAN))?;
    for i in 0..map.cells().len() {
        if (rows.cells()[i].0 as i64) < 0 && cols.cells()[i].0 & COL_SPAN != 0 {
            map.cells_mut()[i].0 |= ROW_SPAN | COL_SPAN;
        }
    }
    Ok(())
}

/// Keeps only the outline of a convex shape: a cell is emptied when it lies strictly between
/// filled cells both along its row and along its column.
pub fn isolate_edge_cells_of_convex_cellmap(map: &mut Cellmap) -> CellmapResult<()> {
    check(map)?;
    let mut rows = map.clone();
    isolate_edge_cells_in_row(&mut rows)?;
    let mut cols = map.clone();
    isolate_edge_cells_in_column(&mut cols)?;
    for i in 0..map.cells().len() {
        if rows.cells()[i].0 == 0 && cols.cells()[i].0 == 0 {
            map.cells_mut()[i] = Cell(0);
        }
    }
    Ok(())
}

/// Compares two maps lined up on their middles. Returns whether they are the same and a copy
/// of the lined-up `a` with bit 63 set on each cell whose filled state differs from `b` and
/// from every neighbour of it in `b`. With `first_only` the comparison stops at the first
/// such cell.
pub fn is_same_with_diff(
    a: &Cellmap,
    b: &Cellmap,
    first_only: bool,
) -> CellmapResult<(bool, Cellmap)> {
    check(a)?;
    check(b)?;
    let mut a = a.clone();
    let mut b = b.clone();
    let _ = make_center_same(&a, &mut b);
    let _ = make_origin_same(&mut a, &mut b);
    let mut diff = a.clone();
    let mut same = true;
    'scan: for r in 0..a.rows() {
        for c in 0..a.cols() {
            let filled = a.get_cell(r, c).0 != 0;
            let Some(other) = b.cells().get((r * b.cols() + c) as usize) else {
                continue;
            };
            if filled == (other.0 != 0) {
                continue;
            }
            let near = b.get_adjecent_cells(r, c, 1);
            if near.iter().any(|&i| filled == (b.cells()[i].0 != 0)) {
                continue;
            }
            diff.get_cell_mut(r, c).0 |= ROW_SPAN;
            same = false;
            if first_only {
                break 'scan;
            }
        }
    }
    Ok((same, diff))
}

/// Whether two maps lined up on their middles have the same filled cells, allowing each
/// difference to be made up by a neighbouring cell.
pub fn is_same(a: &Cellmap, b: &Cellmap, first_only: bool) -> CellmapResult<bool> {
    is_same_with_diff(a, b, first_only).map(|(same, _)| same)
}

/// Whether one map contains the other, lined up on their middles: their union looks the
/// same as one of them. Returns (one contains the other, `b` contains `a`).
pub fn contains(a: &Cellmap, b: &Cellmap) -> CellmapResult<(bool, bool)> {
    check(a)?;
    check(b)?;
    let mut a = a.clone();
    let mut b = b.clone();
    let _ = make_center_same(&a, &mut b);
    let _ = make_origin_same(&mut a, &mut b);
    let mut union = a.clone();
    for i in 0..a.cells().len() {
        let v = b.cells().get(i).map_or(0, |c| c.0) | a.cells()[i].0;
        union.cells_mut()[i] = Cell(v);
    }
    if let Ok(true) = is_same(&union, &a, true) {
        return Ok((true, false));
    }
    match is_same(&union, &b, true) {
        Ok(true) => Ok((true, true)),
        Ok(false) => Ok((false, false)),
        Err(e) => Err(e),
    }
}

/// Whether two maps show the same shape, allowing one to contain the other and to be
/// mirrored. Maps differing by more than 5 rows or 5 columns never are. Tries `b` as it is,
/// mirrored top to bottom, mirrored left to right, then both. Returns (same shape, `b`
/// contains `a` in the placement found).
pub fn is_fungible(a: &Cellmap, b: &Cellmap) -> CellmapResult<(bool, bool)> {
    check(a)?;
    check(b)?;
    if (a.rows() as i32 - b.rows() as i32).abs() > 5
        || (a.cols() as i32 - b.cols() as i32).abs() > 5
    {
        return Ok((false, false));
    }
    if let Ok((true, inner)) = contains(a, b) {
        return Ok((true, inner));
    }
    let mut flipped = b.clone();
    flipped.mirror(true);
    if let Ok((true, inner)) = contains(a, &flipped) {
        return Ok((true, inner));
    }
    let mut turned = b.clone();
    turned.mirror(false);
    if let Ok((true, inner)) = contains(a, &turned) {
        return Ok((true, inner));
    }
    turned.mirror(true);
    match contains(a, &turned) {
        Ok((true, inner)) => Ok((true, inner)),
        Ok(_) => Ok((false, false)),
        Err(e) => Err(e),
    }
}

/// One map over the region around all of them (at the first map's resolution), each cell
/// or-ed from the cells of every map at its place. None for no maps; a copy for one.
pub fn merge_cellmaps(maps: &[Cellmap]) -> Option<Cellmap> {
    let first = maps.first()?;
    if maps.len() == 1 {
        return Some(first.clone());
    }
    let mut min_x = first.d_min_x_loc();
    let mut min_y = first.d_min_y_loc();
    let mut max_x = min_x + first.x_length();
    let mut max_y = min_y + first.y_length();
    for m in &maps[1..] {
        let x = m.d_min_x_loc();
        if !matches!(
            min_x.partial_cmp(&x),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ) {
            min_x = x;
        }
        let mx = x + m.x_length();
        max_x = if mx <= max_x { max_x } else { mx };
        let y = m.d_min_y_loc();
        if !matches!(
            min_y.partial_cmp(&y),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ) {
            min_y = y;
        }
        let my = y + m.y_length();
        max_y = if my <= max_y { max_y } else { my };
    }
    let res = *first.res();
    let mut out = Cellmap::over(res, min_x, min_y, max_x - min_x, max_y - min_y, 0);
    let oc = out.cols() as i32;
    for m in maps {
        for r in 0..m.rows() {
            for c in 0..m.cols() {
                let (x, y) = m.cell_loc(r, c);
                let row = res.apply(y - min_y);
                let col = res.apply(x - min_x);
                let i = row.wrapping_mul(oc).wrapping_add(col) as u32 as usize;
                if let Some(cell) = out.cells_mut().get_mut(i) {
                    cell.0 |= m.get_cell(r, c).0;
                }
            }
        }
    }
    Some(out)
}

/// Or-s `b` into `a`, growing `a` to the region around both first.
pub fn merge_into(a: &mut Cellmap, b: &Cellmap) -> CellmapResult<()> {
    check(a)?;
    check(b)?;
    let mut b = b.clone();
    make_origin_same(a, &mut b)?;
    for i in 0..a.cells().len() {
        let v = b.cells()[i].0;
        a.cells_mut()[i].0 |= v;
    }
    Ok(())
}

/// The cells of `map` inside a box, as a map over the box (cells outside `map` empty).
pub fn get_cellmap_for_area(map: &Cellmap, area: &Extents) -> Option<Cellmap> {
    if map.is_empty() {
        return None;
    }
    let corners = [
        AliveCell::new(area[0][0], area[0][1], 0),
        AliveCell::new(area[1][0], area[1][1], 0),
    ];
    let mut out = Cellmap::from_alive_cells(*map.res(), &corners, false);
    for r in 0..out.rows() {
        let sr = out.min_y_loc() + r as i32;
        if !(map.min_y_loc() <= sr && sr < map.rows() as i32 + map.min_y_loc()) {
            continue;
        }
        for c in 0..out.cols() {
            let sc = out.min_x_loc() + c as i32;
            if map.min_x_loc() <= sc && sc < map.cols() as i32 + map.min_x_loc() {
                let i =
                    (sc + (map.cols() as i32 * (sr - map.min_y_loc()) - map.min_x_loc())) as u32;
                let v = map.cell(i);
                *out.get_cell_mut(r, c) = v;
            }
        }
    }
    Some(out)
}

/// Runs of equal cells in storage order, as (count, value). As built, the first run counts
/// one cell short, the last run is closed by its own count when the final cell continues it,
/// and a final cell starting a new run is listed with a count of 1.
pub fn get_consecutive_count_values_in_cellmap(map: &Cellmap) -> CellmapResult<Vec<(u32, Cell)>> {
    check(map)?;
    let cells = map.cells();
    let mut out = Vec::new();
    let mut value = Cell(0);
    let mut count = 0u32;
    for (i, &cell) in cells.iter().enumerate() {
        if i == 0 {
            value = cell;
        } else if i == cells.len() - 1 {
            if value == cell {
                out.push((count, value));
                count += 1;
            } else {
                out.push((count, value));
                out.push((1, cell));
            }
        } else if value == cell {
            count += 1;
        } else {
            out.push((count, value));
            value = cell;
            count = 1;
        }
    }
    Ok(out)
}

/// One row with a cell per column, bit 63 set where the column has a filled cell. The row
/// keeps the map's region with a height of one cell size.
pub fn get_hz_reduced_cellmap(map: &Cellmap) -> CellmapResult<Cellmap> {
    check(map)?;
    let mut out = Cellmap::with_region(
        *map.res(),
        1,
        map.cols(),
        map.min_x_loc(),
        map.min_y_loc(),
        map.d_min_x_loc(),
        map.d_min_y_loc(),
        map.x_length(),
        map.res().value,
        0,
    );
    for c in 0..map.cols() {
        let any = map.get_col(c).iter().any(|&i| map.cells()[i].0 != 0);
        let cell = out.cell_mut(c);
        if any {
            cell.0 |= ROW_SPAN;
        } else {
            cell.0 &= !ROW_SPAN;
        }
    }
    Ok(out)
}

/// Unrolls a map around its middle: row `k` of the result is the ring at distance `k`, the
/// column the arc length along it. The radius is half the larger side when `square` is set,
/// otherwise half the diagonal.
pub fn unwrap(map: &Cellmap, square: bool) -> CellmapResult<Cellmap> {
    check(map)?;
    let rows = map.rows();
    let cols = map.cols();
    let diag = ((rows * rows + cols * cols) as f64).sqrt();
    let size = if square {
        rows.max(cols) as u64
    } else {
        diag as u64
    };
    let radius = ((size as u32) as f64 * 0.5).ceil();
    let out_rows = radius as i64 as u32;
    let out_cols = (((radius as i64) as u32) as f64 * std::f64::consts::TAU) as i64 as u32;
    let mut out = Cellmap::with_cells(*map.res(), out_rows, out_cols, 0, 0, 0);
    let n_rows = out.rows() as i32;
    let n_cols = out.cols() as i32;
    for r in 0..rows {
        for c in 0..cols {
            let value = map.get_cell(r, c);
            if value.0 == 0 {
                continue;
            }
            let dx = c as i32 - cols as i32 / 2;
            let dy = r as i32 - rows as i32 / 2;
            let dist = ((dy * dy + dx * dx) as f32).sqrt().round() as i32;
            let ring = dist.min(n_rows - 1);
            let start = ((dy as f64).atan2(dx as f64) * n_rows as f64) as i32;
            let span = if ring == 0 {
                n_cols
            } else {
                (n_rows as f64 / ring as f64).round() as i32
            };
            let wrap = |mut i: i32| {
                while i < 0 {
                    i += n_cols;
                }
                while n_cols < i {
                    i -= n_cols;
                }
                i
            };
            for k in 0..span {
                for i in [wrap(k + start), wrap(start - k)] {
                    let index = (ring * n_cols + i) as u32 as usize;
                    if let Some(cell) = out.cells_mut().get_mut(index) {
                        cell.0 |= value.0;
                    }
                }
            }
        }
    }
    Ok(out)
}

/// Rolls a map up around a middle: row `r` becomes the circle of radius `r`, column `c` the
/// angle `c / rows` (radians). Each cell is written at the rounded-up, rounded-down and
/// nearest places of its point.
pub fn wrap(map: &Cellmap) -> CellmapResult<Cellmap> {
    check(map)?;
    let n = map.rows() * 2;
    let mut out = Cellmap::with_cells(*map.res(), n, n, 0, 0, 0);
    let mid_r = out.rows() as i32 / 2;
    let mid_c = out.cols() as i32 / 2;
    let oc = out.cols() as i32;
    let rows = map.rows() as f64;
    for r in 0..map.rows() {
        for c in 0..map.cols() {
            let t = c as f64 / rows;
            let x = t.cos() * r as f64;
            let y = t.sin() * r as f64;
            let value = map.get_cell(r, c);
            for (px, py) in [
                (x.ceil(), y.ceil()),
                (x.floor(), y.floor()),
                (x.round(), y.round()),
            ] {
                let i = ((px as i32 + mid_c) + (py as i32 + mid_r) * oc) as u32 as usize;
                if let Some(cell) = out.cells_mut().get_mut(i) {
                    *cell = value;
                }
            }
        }
    }
    Ok(out)
}

/// Which side two mirrored cells must match on: their own place or a neighbour of it.
fn mirrored_match(map: &Cellmap, a: (u32, u32), b: (u32, u32)) -> bool {
    const TOP: u64 = 0xff00_0000_0000_0000;
    let va = map.get_cell(a.0, a.1).0 | TOP;
    let vb = map.get_cell(b.0, b.1).0 | TOP;
    if va ^ vb == 0 {
        return true;
    }
    let near_b = map.get_adjecent_cells(b.0, b.1, 1);
    if !near_b.iter().any(|&i| (map.cells()[i].0 | TOP) ^ va == 0) {
        return false;
    }
    let near_a = map.get_adjecent_cells(a.0, a.1, 1);
    near_a.iter().any(|&i| (map.cells()[i].0 | TOP) ^ vb == 0)
}

/// Whether the map is the same mirrored top to bottom (ignoring the top byte of each cell,
/// allowing a neighbouring cell to stand in). Returns that and a map marking bit 0 on each
/// mismatched pair; with `first_only` the check stops at the first mismatch.
pub fn is_hz_symmetric(map: &Cellmap, first_only: bool) -> CellmapResult<(bool, Cellmap)> {
    check(map)?;
    let mut marks = Cellmap::like(map, 0);
    let mut symmetric = true;
    let last = map.rows() - 1;
    'scan: for c in 0..map.cols() {
        for r in 0..map.rows() / 2 {
            if !mirrored_match(map, (r, c), (last - r, c)) {
                marks.get_cell_mut(r, c).0 |= 1;
                marks.get_cell_mut(last - r, c).0 |= 1;
                symmetric = false;
                if first_only {
                    break 'scan;
                }
            }
        }
    }
    Ok((symmetric, marks))
}

/// Whether the map is the same mirrored left to right, as [`is_hz_symmetric`] does top to
/// bottom; mismatches are marked with bit 1.
pub fn is_vl_symmetric(map: &Cellmap, first_only: bool) -> CellmapResult<(bool, Cellmap)> {
    check(map)?;
    let mut marks = Cellmap::like(map, 0);
    let mut symmetric = true;
    let last = map.cols() - 1;
    'scan: for c in 0..map.cols() / 2 {
        for r in 0..map.rows() {
            if !mirrored_match(map, (r, c), (r, last - c)) {
                marks.get_cell_mut(r, c).0 |= 2;
                marks.get_cell_mut(r, last - c).0 |= 2;
                symmetric = false;
                if first_only {
                    break 'scan;
                }
            }
        }
    }
    Ok((symmetric, marks))
}

/// Which mirror symmetries the map has: bit 0 top to bottom, bit 1 left to right. The map
/// returned alongside is empty.
pub fn is_symmetric(map: &Cellmap, first_only: bool) -> CellmapResult<(u8, Cellmap)> {
    check(map)?;
    let mut flags = 0;
    if let Ok((true, _)) = is_hz_symmetric(map, first_only) {
        flags = 1;
    }
    if let Ok((true, _)) = is_vl_symmetric(map, first_only) {
        flags |= 2;
    }
    Ok((flags, Cellmap::like(map, 0)))
}

/// What the cells of a circular element hold.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CircularStructuralElementType {
    /// `value` inside the circle, 0 outside.
    Flat = 0,
    /// `value` less the distance inside, 0 outside.
    Cone = 1,
    /// `value` inside, minus `value` outside.
    FlatSigned = 2,
    /// `value` less the distance, inside and out.
    ConeSigned = 3,
}

fn cone_value(rows: u32, cols: u32, r: u32, c: u32, value: u64) -> i64 {
    let half_r = rows >> 1;
    let half_c = cols >> 1;
    let dy = (half_r as i32 - r as i32).abs() as f64 * (value as f64 / half_r as f64);
    let dx = (half_c as i32 - c as i32).abs() as f64 * (value as f64 / half_c as f64);
    let d = (dx * dx + dy * dy).sqrt().floor();
    (value as i64).wrapping_sub(d as i64)
}

/// A circle (an ellipse for unequal sizes) as a structuring element of `rows` by `cols`
/// cells centred on its middle cell, distances scaled so the edge lies at `value`. Fails
/// below 4 cells either way.
pub fn make_circular_structural_element(
    res: crate::cellmap::Resolution,
    rows: u32,
    cols: u32,
    value: u64,
    kind: CircularStructuralElementType,
) -> CellmapResult<crate::structuring_element::StructuringElement> {
    if rows < 4 || cols < 4 {
        return Err(CellmapError::Empty);
    }
    let mut map = Cellmap::with_size(res, rows, cols, 0);
    for r in 0..rows {
        for c in 0..cols {
            let diff = cone_value(rows, cols, r, c, value);
            let v = if diff < 0 {
                match kind {
                    CircularStructuralElementType::Flat | CircularStructuralElementType::Cone => 0,
                    CircularStructuralElementType::FlatSigned => value.wrapping_neg(),
                    CircularStructuralElementType::ConeSigned => diff as u64,
                }
            } else {
                match kind {
                    CircularStructuralElementType::Flat
                    | CircularStructuralElementType::FlatSigned => value,
                    _ => diff as u64,
                }
            };
            *map.get_cell_mut(r, c) = Cell(v);
        }
    }
    Ok(crate::structuring_element::StructuringElement::new(
        map,
        rows >> 1,
        cols >> 1,
    ))
}

/// A square circular element of `size` cells.
pub fn make_square_circular_structural_element(
    res: crate::cellmap::Resolution,
    size: u32,
    value: u64,
    kind: CircularStructuralElementType,
) -> CellmapResult<crate::structuring_element::StructuringElement> {
    make_circular_structural_element(res, size, size, value, kind)
}

/// How closeness to a circle is scored.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CircularCheckLogic {
    /// Cone weights inside the inscribed circle, weights 3.65 times steeper outside it.
    Penalised = 0,
    /// One per filled cell inside, the cone value outside.
    Counted = 1,
    /// Cone weights inside and out.
    Weighted = 2,
}

/// How close to a circle a shape scored.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CircularCheckTolarance {
    /// Not circular.
    None = 0,
    /// Above 98 %.
    Tight = 1,
    /// Above 96 %, up to 98 %.
    Medium = 2,
    /// Above 94 %, up to 96 %.
    Loose = 4,
}

/// The cone over the map's size, its height half the larger side; none below 4 cells.
fn circle_cone(map: &Cellmap, scale: f64) -> Option<Vec<i64>> {
    let (rows, cols) = (map.rows(), map.cols());
    if rows < 4 || cols < 4 {
        return None;
    }
    let half = if cols <= rows { rows >> 1 } else { cols >> 1 } as u64;
    let value = (half as f64 * scale) as u64;
    let mut out = Vec::with_capacity((rows * cols) as usize);
    for r in 0..rows {
        for c in 0..cols {
            out.push(cone_value(rows, cols, r, c, value));
        }
    }
    Some(out)
}

fn circle_score(map: &Cellmap, logic: CircularCheckLogic) -> f64 {
    let Some(cone) = circle_cone(map, 1.0) else {
        return 0.0;
    };
    let weights: Vec<i64> = match logic {
        CircularCheckLogic::Penalised => {
            let Some(steep) = circle_cone(map, 3.65) else {
                return 0.0;
            };
            cone.iter()
                .zip(&steep)
                .map(|(&a, &b)| if a < 1 { b } else { a })
                .collect()
        }
        CircularCheckLogic::Counted => cone.iter().map(|&a| if a > 0 { 1 } else { a }).collect(),
        CircularCheckLogic::Weighted => cone.clone(),
    };
    let total: i64 = cone.iter().filter(|&&a| a >= 1).sum();
    let score: i64 = map
        .cells()
        .iter()
        .zip(&weights)
        .map(|(c, &w)| if c.0 == 0 { 0 } else { w })
        .sum();
    (score as f64 * 100.0) / total as f64
}

/// Whether a shape is round: its filled outline is scored against a circle over its box.
/// Returns (circular, score in percent, tolerance band). A shape with no outline cells left
/// scores 100 and is not circular.
pub fn is_circular(
    map: &Cellmap,
    logic: CircularCheckLogic,
) -> CellmapResult<(bool, f64, CircularCheckTolarance)> {
    check(map)?;
    let mut shape = map.clone();
    shape.trim(side::ALL);
    let _ = fill_convex_cellmap(&mut shape);
    let mut outline = shape.clone();
    isolate_edge_cells_of_convex_cellmap(&mut outline)?;
    if outline.cells().is_empty() {
        return Ok((false, 100.0, CircularCheckTolarance::None));
    }
    let percent = circle_score(&shape, logic);
    if 94.0 < percent {
        let band = if percent <= 98.0 {
            if 96.0 < percent {
                CircularCheckTolarance::Medium
            } else {
                CircularCheckTolarance::Loose
            }
        } else {
            CircularCheckTolarance::Tight
        };
        return Ok((true, percent, band));
    }
    Ok((false, percent, CircularCheckTolarance::None))
}

/// Records that labels `a` and `b` belong to the same loop. Each set holds labels; the
/// smaller label goes with the larger one's set, and two sets are joined into the first.
fn join_labels(sets: &mut Vec<Vec<u64>>, a: u64, b: u64) {
    let (lo, hi) = (a.min(b), a.max(b));
    let lo_set = sets.iter().position(|s| s.contains(&lo));
    let hi_set = sets.iter().position(|s| s.contains(&hi));
    match (lo_set, hi_set) {
        (None, None) => sets.push(vec![lo, hi]),
        (Some(i), None) => sets[i].push(hi),
        (None, Some(j)) => sets[j].push(lo),
        (Some(i), Some(j)) => {
            if i != j {
                let moved = std::mem::take(&mut sets[j]);
                sets[i].extend(moved);
            }
        }
    }
}

/// Labels the connected loops of a map: every filled cell gets the number of the loop it
/// belongs to (cells touching along a side or a corner are connected), empty cells get 0.
/// Loops are numbered by the order they are first met, scanning rows upward and each row
/// from the left; a loop takes the smallest number of the pieces it joins.
pub fn explode_cellmap_into_connected_loops(map: &Cellmap) -> CellmapResult<Cellmap> {
    check(map)?;
    let (rows, cols) = (map.rows(), map.cols());
    let mut out = Cellmap::like(map, 0);
    let mut sets: Vec<Vec<u64>> = Vec::new();
    let mut next = 0u64;
    for r in 0..rows {
        for c in 0..cols {
            if map.get_cell(r, c).is_empty() {
                out.get_cell_mut(r, c).0 = 0;
                continue;
            }
            let up_right_ok = r != 0 && c < cols - 1;
            let up_left_ok = r != 0 && c != 0;
            let left = if c != 0 { out.get_cell(r, c - 1).0 } else { 0 };
            let up = if r != 0 { out.get_cell(r - 1, c).0 } else { 0 };
            let up_left = if up_left_ok {
                out.get_cell(r - 1, c - 1).0
            } else {
                0
            };
            let up_right = if up_right_ok {
                out.get_cell(r - 1, c + 1).0
            } else {
                0
            };
            let label = if left != 0 {
                for other in [up, up_left, up_right] {
                    if other != 0 && other != left {
                        join_labels(&mut sets, left, other);
                    }
                }
                left
            } else if up != 0 {
                up
            } else if up_left != 0 {
                if up_right != 0 && up_right != up_left {
                    join_labels(&mut sets, up_left, up_right);
                }
                up_left
            } else if up_right != 0 {
                up_right
            } else {
                next += 1;
                next
            };
            out.get_cell_mut(r, c).0 = label;
        }
    }
    for set in &mut sets {
        set.sort_unstable();
    }
    out.for_each_cell(|cell| {
        if let Some(set) = sets.iter().find(|s| s.contains(&cell.0)) {
            cell.0 = set[0];
        }
    });
    Ok(out)
}

/// Splits a labelled map into one map per distinct non-zero value, smallest value first.
/// Each piece covers just the cells holding its value, at their place on the sheet.
pub fn split_into_unique_cellmaps(map: &Cellmap) -> CellmapResult<Vec<Cellmap>> {
    check(map)?;
    let mut values: Vec<u64> = map
        .cells()
        .iter()
        .map(|c| c.0)
        .filter(|&v| v != 0)
        .collect();
    values.sort_unstable();
    values.dedup();
    let cols = map.cols();
    let mut out = Vec::with_capacity(values.len());
    for v in values {
        let (mut r0, mut r1, mut c0, mut c1) = (u32::MAX, 0u32, u32::MAX, 0u32);
        for (i, cell) in map.cells().iter().enumerate() {
            if cell.0 == v {
                let (r, c) = (i as u32 / cols, i as u32 % cols);
                r0 = r0.min(r);
                r1 = r1.max(r);
                c0 = c0.min(c);
                c1 = c1.max(c);
            }
        }
        let mut piece = Cellmap::with_cells(
            *map.res(),
            r1 - r0 + 1,
            c1 - c0 + 1,
            c0 as i32 + map.min_x_loc(),
            map.min_y_loc() + r0 as i32,
            0,
        );
        for (i, cell) in map.cells().iter().enumerate() {
            if cell.0 == v {
                let (r, c) = (i as u32 / cols, i as u32 % cols);
                piece.get_cell_mut(r - r0, c - c0).0 = v;
            }
        }
        out.push(piece);
    }
    Ok(out)
}

/// A repeating horizontal section found in a map: the section width in columns, the map
/// with bit 63 set where a column differs from the one a section width to its left, that
/// map reduced to one row, and the runs of that row.
#[derive(Clone, Debug)]
pub struct UniqueSection {
    /// Section width in columns.
    pub width: u32,
    /// The map marking the differences.
    pub marked: Cellmap,
    /// `marked` reduced to one row.
    pub reduced: Cellmap,
    /// Run lengths of `reduced`.
    pub runs: Vec<(u32, Cell)>,
}

fn largest_empty_run(runs: &[(u32, Cell)]) -> u32 {
    runs.iter()
        .filter(|r| r.1.is_empty())
        .map(|r| r.0)
        .max()
        .unwrap_or(0)
}

const MARK: u64 = 1 << 63;

/// Looks for the width at which the map repeats horizontally. Every width from 1 up to
/// `max_width` (or a quarter of the columns when `max_width` is negative or more than half
/// of them) is tried: each column is compared with the one a width to its left, and a
/// difference counts unless a neighbour within `depth` cells (0 below 20 rows or columns,
/// at most 2 from a width of 11) of that left cell matches. The width whose reduced row has
/// the longest stretch without differences wins, the narrower on a tie; it is returned when
/// that stretch is longer than 30% of the columns.
pub fn find_unique_section_hz(
    map: &Cellmap,
    max_width: i32,
    depth: i32,
) -> CellmapResult<Option<UniqueSection>> {
    check(map)?;
    let (rows, cols) = (map.rows(), map.cols());
    let limit = if max_width < 0 || ((cols >> 1) as i32) < max_width {
        cols >> 2
    } else {
        max_width as u32
    };
    if limit == 0 {
        return Ok(None);
    }
    let depth = if cols < 20 || rows < 20 { 0 } else { depth };
    // Whether any cell is empty: then cells compare by being filled, otherwise by value.
    let by_fill = map.cells().iter().any(|c| c.is_empty());
    let differs = |a: Cell, b: Cell| {
        if by_fill {
            a.is_empty() != b.is_empty()
        } else {
            a.0 ^ b.0 != 0
        }
    };
    let mut found: Vec<UniqueSection> = Vec::new();
    for w in 1..limit {
        let mut marked = Cellmap::like(map, 0);
        for c in 0..w {
            for r in 0..rows {
                marked.get_cell_mut(r, c).0 |= MARK;
            }
        }
        let mut start = w;
        while start < cols {
            let next;
            if start == w {
                for c in 0..w {
                    for r in 0..rows {
                        *marked.get_cell_mut(r, c) = map.get_cell(r, c);
                    }
                }
                next = w + start;
            } else {
                next = start + w;
                if next < cols {
                    for r in 0..rows {
                        for c in start..next {
                            let cur = map.get_cell(r, c);
                            if !differs(map.get_cell(r, c - w), cur) {
                                continue;
                            }
                            if start != 0 && w > 2 {
                                let d = if depth > 1 && w > 10 { 2 } else { depth };
                                let near = map.get_adjecent_cells(r, c - w, d);
                                if !near.is_empty()
                                    && near
                                        .iter()
                                        .any(|&i| map.cells()[i].is_empty() == cur.is_empty())
                                {
                                    continue;
                                }
                            }
                            marked.get_cell_mut(r, c).0 |= MARK;
                        }
                    }
                } else {
                    for c in start..cols {
                        for r in 0..rows {
                            *marked.get_cell_mut(r, c) = map.get_cell(r, c);
                        }
                    }
                }
            }
            start = next;
        }
        let Ok(reduced) = get_hz_reduced_cellmap(&marked) else {
            continue;
        };
        let runs = get_consecutive_count_values_in_cellmap(&reduced).unwrap_or_default();
        found.push(UniqueSection {
            width: w,
            marked,
            reduced,
            runs,
        });
    }
    found.sort_by(|a, b| {
        let (ea, eb) = (largest_empty_run(&a.runs), largest_empty_run(&b.runs));
        eb.cmp(&ea).then(a.width.cmp(&b.width))
    });
    Ok(found
        .into_iter()
        .next()
        .filter(|best| cols as f64 * 0.3 < largest_empty_run(&best.runs) as f64))
}

/// A map over the same region with every cell marked (bit 63). The product reads the long
/// empty stretches of the map's reduced row here but leaves the result untouched by them.
pub fn get_unique_section_filled_cellmap(map: &Cellmap) -> CellmapResult<Cellmap> {
    check(map)?;
    let out = Cellmap::like(map, MARK);
    get_hz_reduced_cellmap(map)?;
    Ok(out)
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::cellmap::{MapStrategy, Resolution};

    fn res() -> Resolution {
        Resolution::new(1.0, MapStrategy::Ceil, 0)
    }

    fn square(n: u32, at: (i32, i32)) -> Cellmap {
        let mut m = Cellmap::with_cells(res(), n, n, at.0, at.1, 0);
        for i in 0..n {
            *m.get_cell_mut(0, i) = Cell(1);
            *m.get_cell_mut(n - 1, i) = Cell(1);
            *m.get_cell_mut(i, 0) = Cell(1);
            *m.get_cell_mut(i, n - 1) = Cell(1);
        }
        m
    }

    #[test]
    fn a_square_outline_fills_and_isolates_back() {
        let mut m = square(5, (0, 0));
        fill_convex_cellmap(&mut m).unwrap();
        assert!(m.cells().iter().all(|c| c.0 != 0));
        let mut outline = square(5, (0, 0));
        let before = outline.clone();
        isolate_edge_cells_of_convex_cellmap(&mut outline).unwrap();
        assert_eq!(outline, before);
    }

    #[test]
    fn lining_up_and_comparing() {
        let a = square(10, (0, 0));
        let b = square(10, (10, 4));
        assert!(is_same(&a, &b, true).unwrap());
        let small = square(4, (0, 0));
        let (one, inner) = contains(&a, &small).unwrap();
        assert!(!one && !inner);
        let mut filled = square(10, (0, 0));
        fill_convex_cellmap(&mut filled).unwrap();
        filled.black_and_white();
        let (one, inner) = contains(&filled, &small).unwrap();
        assert!(one && !inner);
    }

    #[test]
    fn merging_covers_both_regions() {
        let a = square(2, (0, 0));
        let b = square(2, (5, 0));
        let m = merge_cellmaps(&[a, b]).unwrap();
        assert_eq!((m.rows(), m.cols()), (2, 7));
        assert_eq!(m.get_cell(0, 6), Cell(1));
        assert_eq!(m.get_cell(0, 3), Cell(0));
    }

    #[test]
    fn a_disc_is_circular_and_a_bar_is_not() {
        let mut disc = Cellmap::with_size(res(), 21, 21, 0);
        for r in 0..21i32 {
            for c in 0..21i32 {
                if (r - 10) * (r - 10) + (c - 10) * (c - 10) <= 100 {
                    *disc.get_cell_mut(r as u32, c as u32) = Cell(1);
                }
            }
        }
        let (round, percent, _) = is_circular(&disc, CircularCheckLogic::Weighted).unwrap();
        assert!(round, "{percent}");
        let bar = Cellmap::with_size(res(), 4, 20, 1);
        assert!(!is_circular(&bar, CircularCheckLogic::Penalised).unwrap().0);
        assert_eq!(is_symmetric(&disc, false).unwrap().0, 3);
    }

    #[test]
    fn run_lengths_count_as_built() {
        let mut m = Cellmap::with_size(res(), 1, 5, 0);
        *m.get_cell_mut(0, 3) = Cell(2);
        *m.get_cell_mut(0, 4) = Cell(2);
        let runs = get_consecutive_count_values_in_cellmap(&m).unwrap();
        assert_eq!(runs, vec![(2, Cell(0)), (1, Cell(2))]);
    }

    fn grid(rows: &[&str]) -> Cellmap {
        let (h, w) = (rows.len() as u32, rows[0].len() as u32);
        let mut m = Cellmap::with_cells(res(), h, w, 0, 0, 0);
        for (r, line) in rows.iter().enumerate() {
            for (c, ch) in line.chars().enumerate() {
                if ch == '#' {
                    *m.get_cell_mut(r as u32, c as u32) = Cell(1);
                }
            }
        }
        m
    }

    #[test]
    fn loops_join_through_corners_and_take_the_smallest_label() {
        // Row 0 is the bottom. The two arms of the U get labels 1 and 2 and join at the top.
        let m = grid(&["#..#", "#..#", "####", "....", ".#.."]);
        let labels = explode_cellmap_into_connected_loops(&m).unwrap();
        let mut seen: Vec<u64> = labels
            .cells()
            .iter()
            .map(|c| c.0)
            .filter(|&v| v != 0)
            .collect();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen, vec![1, 3]);
        let diagonal = grid(&["#.", ".#"]);
        let one = explode_cellmap_into_connected_loops(&diagonal).unwrap();
        assert!(one.cells().iter().all(|c| c.0 == 0 || c.0 == 1));
    }

    #[test]
    fn pieces_keep_their_place() {
        let m = grid(&["##...", "##...", ".....", "...##"]);
        let labels = explode_cellmap_into_connected_loops(&m).unwrap();
        let pieces = split_into_unique_cellmaps(&labels).unwrap();
        assert_eq!(pieces.len(), 2);
        assert_eq!((pieces[0].rows(), pieces[0].cols()), (2, 2));
        assert_eq!((pieces[0].min_x_loc(), pieces[0].min_y_loc()), (0, 0));
        assert_eq!((pieces[1].rows(), pieces[1].cols()), (1, 2));
        assert_eq!((pieces[1].min_x_loc(), pieces[1].min_y_loc()), (3, 3));
    }

    #[test]
    fn a_comb_repeats_every_four_columns() {
        // 24 rows by 40 columns: a tooth two columns wide every four columns. With no
        // neighbour tolerance only whole periods match; the narrowest one wins.
        let mut m = Cellmap::with_cells(res(), 24, 40, 0, 0, 0);
        for r in 0..24 {
            for c in 0..40 {
                if c % 4 < 2 {
                    *m.get_cell_mut(r, c) = Cell(1);
                }
            }
        }
        let found = find_unique_section_hz(&m, -1, 0)
            .unwrap()
            .expect("a repeat");
        assert_eq!(found.width, 4);
        let solid = Cellmap::with_cells(res(), 24, 40, 0, 0, 1);
        let all = get_unique_section_filled_cellmap(&solid).unwrap();
        assert!(all.cells().iter().all(|c| c.0 == MARK));
    }
}
