//! The 3D arrange engine: first-fit placement of part boxes on a voxel grid.
//!
//! Every quantity is in millimetres in the frame the front end works in. The voxel size `v`
//! and the spacing `s` come from [`super::solver::engine_parameters`]. Parts are placed in
//! input order with their original orientation; each takes the first free position of a
//! scan over the region's cells with X varying fastest, then Y, then Z. A placed part is
//! grown by the spacing cell count before it is merged into the region, so later parts
//! keep that many cells away from it. The region walls are not occupied: parts may touch
//! them.

use super::solver::{BoxPackingEngine, BoxPackingJob};

/// Below this a cell remainder counts as none (mm).
const SNAP: f64 = 0.0006;
/// Applied to the distance test of a full-neighbourhood growth step.
const SQRT_3: f64 = 1.732_050_81;
/// Entries of the placement matrix this close to the identity become the identity.
const IDENTITY_SNAP: f64 = 5e-6;

/// The 3D arrange engine.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VoxelBoxPacker;

/// A dense grid of cells.
#[derive(Clone, Debug, PartialEq)]
struct Cells {
    dims: [usize; 3],
    bits: Vec<bool>,
}

impl Cells {
    fn new(dims: [usize; 3]) -> Self {
        Self {
            dims,
            bits: vec![false; dims[0] * dims[1] * dims[2]],
        }
    }

    fn index(&self, i: [usize; 3]) -> usize {
        (i[2] * self.dims[1] + i[1]) * self.dims[0] + i[0]
    }

    fn get(&self, i: [usize; 3]) -> bool {
        self.bits[self.index(i)]
    }

    fn set(&mut self, i: [usize; 3], value: bool) {
        let k = self.index(i);
        self.bits[k] = value;
    }

    /// Whether a signed index lies in the grid.
    fn contains(&self, i: [i64; 3]) -> bool {
        (0..3).all(|a| i[a] >= 0 && (i[a] as usize) < self.dims[a])
    }

    fn each(&self) -> impl Iterator<Item = [usize; 3]> + '_ {
        let [nx, ny, nz] = self.dims;
        (0..nz).flat_map(move |z| (0..ny).flat_map(move |y| (0..nx).map(move |x| [x, y, z])))
    }

    /// The occupied index range on each axis; `None` when nothing is occupied.
    fn occupied_box(&self) -> Option<([usize; 3], [usize; 3])> {
        let mut lo = [usize::MAX; 3];
        let mut hi = [0usize; 3];
        let mut any = false;
        for i in self.each() {
            if self.get(i) {
                any = true;
                for a in 0..3 {
                    lo[a] = lo[a].min(i[a]);
                    hi[a] = hi[a].max(i[a]);
                }
            }
        }
        any.then_some((lo, hi))
    }
}

/// One axis of the region grid: its origin and the usable index range `lo..hi`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct RegionAxis {
    origin: f64,
    lo: i64,
    hi: i64,
}

fn region_axis(min: f64, max: f64, v: f64, centred: bool) -> RegionAxis {
    let extent = max - min;
    let origin = if centred {
        let k = (extent / v).floor();
        (min - v) + (extent - k * v) / 2.0
    } else {
        min - v
    };
    let mut lo = ((min - origin) / v).floor() as i64;
    if (lo as f64) * v + origin < min {
        lo += 1;
    }
    let hi = ((max - origin) / v).floor() as i64;
    RegionAxis { origin, lo, hi }
}

/// A part voxelized on its own grid.
#[derive(Clone, Debug, PartialEq)]
struct PartGrid {
    origin: [f64; 3],
    cells: Cells,
    /// Lowest and highest occupied index on each axis.
    lo: [usize; 3],
    hi: [usize; 3],
}

/// The cell-size tolerance of the touch test.
fn touch_eps(v: f64) -> f64 {
    (v / 10000.0).clamp(1e-5, 0.1)
}

type P3 = [f64; 3];

fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn mid(a: P3, b: P3) -> P3 {
    [
        (a[0] + b[0]) * 0.5,
        (a[1] + b[1]) * 0.5,
        (a[2] + b[2]) * 0.5,
    ]
}

fn length2(a: P3, b: P3) -> f64 {
    let d = sub(a, b);
    (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2]
}

/// The twelve triangles of a box in emission order, as corner numbers `(v0, v1, v2)`.
const BOX_TRIANGLES: [[usize; 3]; 12] = [
    [1, 0, 3],
    [3, 0, 2],
    [4, 5, 6],
    [6, 5, 7],
    [0, 4, 2],
    [2, 4, 6],
    [5, 1, 3],
    [7, 5, 3],
    [3, 2, 7],
    [7, 2, 6],
    [1, 4, 0],
    [5, 4, 1],
];

fn box_triangles(c: &[P3; 8]) -> [[P3; 3]; 12] {
    BOX_TRIANGLES.map(|[a, b, d]| [c[a], c[b], c[d]])
}

/// Whether a triangle's box overlaps the widened grid box (inclusive).
fn in_grid(t: &[P3; 3], lo: P3, hi: P3) -> bool {
    (0..3).all(|a| {
        let mn = t[0][a].min(t[1][a]).min(t[2][a]);
        let mx = t[0][a].max(t[1][a]).max(t[2][a]);
        mn <= hi[a] && mx >= lo[a]
    })
}

/// Splits a triangle until no edge is longer than 0.95 cells; every long edge is split at
/// its midpoint at once. Pieces outside the widened grid box are dropped.
fn subdivide(tri: &[P3; 3], v: f64, lo: P3, hi: P3) -> Vec<[P3; 3]> {
    let limit = v * 0.95 * v * 0.95;
    let mut out = Vec::new();
    if !in_grid(tri, lo, hi) {
        return out;
    }
    let mut stack = vec![*tri];
    while let Some([v0, v1, v2]) = stack.pop() {
        let l01 = length2(v0, v1) > limit;
        let l12 = length2(v1, v2) > limit;
        let l20 = length2(v2, v0) > limit;
        let pieces: Vec<[P3; 3]> = match (l01, l12, l20) {
            (false, false, false) => {
                out.push([v0, v1, v2]);
                continue;
            }
            (true, false, false) => {
                let m01 = mid(v0, v1);
                vec![[v0, m01, v2], [v1, v2, m01]]
            }
            (false, true, false) => {
                let m12 = mid(v1, v2);
                vec![[v0, m12, v2], [v1, m12, v0]]
            }
            (false, false, true) => {
                let m20 = mid(v2, v0);
                vec![[v0, v1, m20], [v1, v2, m20]]
            }
            (true, true, false) => {
                let (m01, m12) = (mid(v0, v1), mid(v1, v2));
                vec![[v1, m12, m01], [v0, m01, m12], [v0, m12, v2]]
            }
            (true, false, true) => {
                let (m01, m20) = (mid(v0, v1), mid(v2, v0));
                vec![[v0, m01, m20], [m01, v1, m20], [m20, v1, v2]]
            }
            (false, true, true) => {
                let (m12, m20) = (mid(v1, v2), mid(v2, v0));
                vec![[v2, m20, m12], [v0, m12, m20], [v0, v1, m12]]
            }
            (true, true, true) => {
                let (m01, m12, m20) = (mid(v0, v1), mid(v1, v2), mid(v2, v0));
                vec![
                    [v0, m01, m20],
                    [v1, m12, m01],
                    [v2, m20, m12],
                    [m01, m12, m20],
                ]
            }
        };
        stack.extend(pieces.into_iter().filter(|t| in_grid(t, lo, hi)));
    }
    out
}

/// The separating-axis triangle–box overlap test; touching counts as overlap.
#[allow(clippy::similar_names)]
fn triangle_box_overlap(tri: &[P3; 3], c: P3, h: P3) -> bool {
    let a = sub(tri[0], c);
    let b = sub(tri[1], c);
    let d = sub(tri[2], c);
    let e0 = sub(b, a);
    let e1 = sub(d, b);
    let e2 = sub(a, d);
    let sep = |p: f64, q: f64, rad: f64| p.min(q) > rad || p.max(q) < -rad;
    let (x, y, z) = (0, 1, 2);
    // Edge E0.
    if sep(
        e0[z] * a[y] - e0[y] * a[z],
        e0[z] * d[y] - e0[y] * d[z],
        e0[z].abs() * h[y] + e0[y].abs() * h[z],
    ) || sep(
        a[z] * e0[x] - a[x] * e0[z],
        e0[x] * d[z] - d[x] * e0[z],
        e0[z].abs() * h[x] + e0[x].abs() * h[z],
    ) || sep(
        b[x] * e0[y] - e0[x] * b[y],
        d[x] * e0[y] - e0[x] * d[y],
        e0[x].abs() * h[y] + e0[y].abs() * h[x],
    ) {
        return false;
    }
    // Edge E1.
    if sep(
        a[y] * e1[z] - a[z] * e1[y],
        d[y] * e1[z] - e1[y] * d[z],
        e1[z].abs() * h[y] + e1[y].abs() * h[z],
    ) || sep(
        a[z] * e1[x] - a[x] * e1[z],
        e1[x] * d[z] - d[x] * e1[z],
        e1[z].abs() * h[x] + e1[x].abs() * h[z],
    ) || sep(
        a[x] * e1[y] - e1[x] * a[y],
        b[x] * e1[y] - e1[x] * b[y],
        e1[x].abs() * h[y] + e1[y].abs() * h[x],
    ) {
        return false;
    }
    // Edge E2.
    if sep(
        a[y] * e2[z] - a[z] * e2[y],
        b[y] * e2[z] - b[z] * e2[y],
        e2[z].abs() * h[y] + e2[y].abs() * h[z],
    ) || sep(
        a[z] * e2[x] - a[x] * e2[z],
        b[z] * e2[x] - b[x] * e2[z],
        e2[z].abs() * h[x] + e2[x].abs() * h[z],
    ) || sep(
        b[x] * e2[y] - b[y] * e2[x],
        d[x] * e2[y] - e2[x] * d[y],
        e2[x].abs() * h[y] + e2[y].abs() * h[x],
    ) {
        return false;
    }
    // The box axes.
    for k in 0..3 {
        let mn = a[k].min(b[k]).min(d[k]);
        let mx = a[k].max(b[k]).max(d[k]);
        if mn > h[k] || mx < -h[k] {
            return false;
        }
    }
    // The triangle plane.
    let n = [
        e0[y] * e1[z] - e0[z] * e1[y],
        e1[x] * e0[z] - e0[x] * e1[z],
        e0[x] * e1[y] - e1[x] * e0[y],
    ];
    let mut vmin = [0.0; 3];
    let mut vmax = [0.0; 3];
    for k in 0..3 {
        if n[k] > 0.0 {
            vmin[k] = -h[k];
            vmax[k] = h[k];
        } else {
            vmin[k] = h[k];
            vmax[k] = -h[k];
        }
    }
    let below = ((vmin[0] - a[0]) * n[0] + n[1] * (vmin[1] - a[1])) + n[2] * (vmin[2] - a[2]);
    let above = ((vmax[0] - a[0]) * n[0] + n[1] * (vmax[1] - a[1])) + n[2] * (vmax[2] - a[2]);
    below <= 0.0 && above >= 0.0
}

fn cross(a: P3, b: P3) -> P3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// The eight corners of a box, numbered by bit (x: 1, y: 2, z: 4).
fn corners(m: P3, mx: P3) -> [P3; 8] {
    let mut out = [[0.0; 3]; 8];
    for (k, c) in out.iter_mut().enumerate() {
        *c = [
            if k & 1 == 0 { m[0] } else { mx[0] },
            if k & 2 == 0 { m[1] } else { mx[1] },
            if k & 4 == 0 { m[2] } else { mx[2] },
        ];
    }
    out
}

/// Voxelizes a part box (f32 values widened to double) on a grid of cell size `v`.
fn voxelize(m: P3, mx: P3, region_extent: P3, n: i64, v: f64) -> PartGrid {
    let mut origin = [0.0; 3];
    let mut dims = [0usize; 3];
    for a in 0..3 {
        let d = mx[a] - m[a];
        let pad = 0f64.max((region_extent[a] - d).min((n as f64) * v + v + v));
        let p = (pad / v).ceil() * v;
        let o = if a < 2 {
            let r = d % v;
            if r > SNAP { (v - r) * 0.5 } else { 0.0 }
        } else {
            0.0
        };
        let lo = (m[a] - p) - o;
        let hi = (p + mx[a]) - o;
        origin[a] = lo;
        dims[a] = (1f64.max(((hi - lo) / v).ceil()) as usize) + 1;
    }
    let mut cells = Cells::new(dims);
    let eps = touch_eps(v);
    for tri in box_triangles(&corners(m, mx)) {
        mark_triangle(&mut cells, origin, v, eps, &tri);
    }
    fill_interior(&mut cells);
    trim(&mut cells, origin, v, m, mx);
    let (lo, hi) = cells.occupied_box().unwrap_or(([0; 3], [0; 3]));
    PartGrid {
        origin,
        cells,
        lo,
        hi,
    }
}

/// Marks the cells a triangle touches: the cells of the vertices of its subdivided
/// triangles, and every cell within one cell of them that the original triangle touches.
fn mark_triangle(cells: &mut Cells, origin: P3, v: f64, eps: f64, tri: &[P3; 3]) {
    let n = cross(sub(tri[1], tri[0]), sub(tri[2], tri[1]));
    let normal_len = ((n[1] * n[1] + n[0] * n[0]) + n[2] * n[2]).sqrt();
    let mut grid_lo = [0.0; 3];
    let mut grid_hi = [0.0; 3];
    for a in 0..3 {
        let hi = origin[a] + (cells.dims[a] as f64) * v;
        grid_lo[a] = origin[a].min(hi) - eps;
        grid_hi[a] = origin[a].max(hi) + eps;
    }
    for piece in subdivide(tri, v, grid_lo, grid_hi) {
        let idx: Vec<[i64; 3]> = piece
            .iter()
            .map(|p| {
                let mut i = [0i64; 3];
                for a in 0..3 {
                    i[a] = ((p[a] - origin[a]) / v).floor() as i64;
                }
                i
            })
            .collect();
        for i in &idx {
            if cells.contains(*i) {
                cells.set([i[0] as usize, i[1] as usize, i[2] as usize], true);
            }
        }
        let mut lo = [0i64; 3];
        let mut hi = [0i64; 3];
        for a in 0..3 {
            let mn = idx.iter().map(|i| i[a]).min().expect("three");
            let mx = idx.iter().map(|i| i[a]).max().expect("three");
            lo[a] = 0.max(mn - 1);
            hi[a] = (cells.dims[a] as i64 - 1).min(mx + 1);
        }
        for z in lo[2]..=hi[2] {
            for y in lo[1]..=hi[1] {
                for x in lo[0]..=hi[0] {
                    let c = [x, y, z];
                    if idx.contains(&c) {
                        continue;
                    }
                    let u = [x as usize, y as usize, z as usize];
                    if cells.get(u) {
                        continue;
                    }
                    let mut bl = [0.0; 3];
                    let mut bh = [0.0; 3];
                    for a in 0..3 {
                        let l = (c[a] as f64) * v + origin[a];
                        let h = l + v;
                        bl[a] = l.min(h) - eps;
                        bh[a] = l.max(h) + eps;
                    }
                    if touches(tri, normal_len, bl, bh) {
                        cells.set(u, true);
                    }
                }
            }
        }
    }
}

/// Whether the original triangle touches a widened cell (all comparisons inclusive).
fn touches(tri: &[P3; 3], normal_len: f64, lo: P3, hi: P3) -> bool {
    let inside = |p: &P3| (0..3).all(|a| lo[a] <= p[a] && p[a] <= hi[a]);
    if tri.iter().any(inside) {
        return true;
    }
    if normal_len >= f64::EPSILON {
        let centre = [
            (hi[0] + lo[0]) * 0.5,
            (hi[1] + lo[1]) * 0.5,
            (hi[2] + lo[2]) * 0.5,
        ];
        let half = [
            (hi[0] - lo[0]) * 0.5,
            (hi[1] - lo[1]) * 0.5,
            (hi[2] - lo[2]) * 0.5,
        ];
        return triangle_box_overlap(tri, centre, half);
    }
    false
}

/// Marks every cell the 6-connected flood from cell (0,0,0) through empty cells does not
/// reach; nothing when that cell is occupied.
fn fill_interior(cells: &mut Cells) {
    if cells.get([0, 0, 0]) {
        return;
    }
    let mut visited = Cells::new(cells.dims);
    let mut stack = vec![[0usize, 0, 0]];
    visited.set([0, 0, 0], true);
    while let Some(c) = stack.pop() {
        for a in 0..3 {
            for step in [-1i64, 1] {
                let mut n = [c[0] as i64, c[1] as i64, c[2] as i64];
                n[a] += step;
                if !cells.contains(n) {
                    continue;
                }
                let u = [n[0] as usize, n[1] as usize, n[2] as usize];
                if visited.get(u) || cells.get(u) {
                    continue;
                }
                visited.set(u, true);
                stack.push(u);
            }
        }
    }
    let all: Vec<_> = cells.each().collect();
    for u in all {
        if !visited.get(u) {
            cells.set(u, true);
        }
    }
}

/// Clears a boundary layer that the box only grazes. The occupied range and its corner
/// cells are measured once, before any axis is trimmed.
fn trim(cells: &mut Cells, origin: P3, v: f64, m: P3, mx: P3) {
    let Some((a, b)) = cells.occupied_box() else {
        return;
    };
    for axis in 0..3 {
        if b[axis] - a[axis] < 1 {
            continue;
        }
        let ca = (a[axis] as f64) * v + origin[axis];
        let cb = (b[axis] as f64) * v + origin[axis];
        let mut low_cleared = false;
        if (ca + v) - SNAP <= m[axis] {
            clear_slab(cells, axis, a[axis], a, b);
            low_cleared = true;
        }
        if mx[axis] <= cb + SNAP && (!low_cleared || b[axis] - a[axis] >= 2) {
            clear_slab(cells, axis, b[axis], a, b);
        }
    }
}

fn clear_slab(cells: &mut Cells, axis: usize, layer: usize, a: [usize; 3], b: [usize; 3]) {
    let (p, q) = match axis {
        0 => (1, 2),
        1 => (0, 2),
        _ => (0, 1),
    };
    for i in a[p]..=b[p] {
        for j in a[q]..=b[q] {
            let mut u = [0usize; 3];
            u[axis] = layer;
            u[p] = i;
            u[q] = j;
            cells.set(u, false);
        }
    }
}

/// The spacing cell count: the spacing in cells, rounded up, never more than the largest
/// region extent; 0 without spacing.
fn spacing_cells(s: f64, v: f64, largest_extent: f64) -> (i64, f64) {
    let e = s.min(largest_extent);
    let n = if s <= 0.0 {
        0
    } else {
        ((e / v).ceil() + 0.5) as i64
    };
    (n, e)
}

/// Grows a placed part by `n` cells: `c` steps over the full 3×3×3 neighbourhood, then
/// `n − c` steps without its eight corners, clipped to the part's own grid.
fn grow(cells: &Cells, n: i64, e: f64, v: f64) -> Cells {
    let limit = e.max(0.0);
    let mut c = 0;
    for k in (0..=n).rev() {
        if (k as f64) * v * SQRT_3 - v * SQRT_3 <= limit {
            c = k;
            break;
        }
    }
    let mut out = cells.clone();
    for step in 0..n {
        let full = step < c;
        let src = out.clone();
        for u in src.each() {
            if !src.get(u) {
                continue;
            }
            for dz in -1i64..=1 {
                for dy in -1i64..=1 {
                    for dx in -1i64..=1 {
                        if !full && dx != 0 && dy != 0 && dz != 0 {
                            continue;
                        }
                        let w = [u[0] as i64 + dx, u[1] as i64 + dy, u[2] as i64 + dz];
                        if out.contains(w) {
                            out.set([w[0] as usize, w[1] as usize, w[2] as usize], true);
                        }
                    }
                }
            }
        }
    }
    out
}

impl BoxPackingEngine for VoxelBoxPacker {
    fn pack(&mut self, job: &BoxPackingJob) -> Vec<(usize, [f64; 3])> {
        let v = f64::from(job.params.resolution);
        let s = f64::from(job.params.spacing);
        let (rmin, rmax) = (job.region_min, job.region_max);
        let axes = [
            region_axis(rmin[0], rmax[0], v, true),
            region_axis(rmin[1], rmax[1], v, true),
            region_axis(rmin[2], rmax[2], v, false),
        ];
        let extent = [rmax[0] - rmin[0], rmax[1] - rmin[1], rmax[2] - rmin[2]];
        let largest = extent[0].max(extent[1]).max(extent[2]);
        let (n, e) = spacing_cells(s, v, largest);
        let dims = axes.map(|ax| ax.hi.max(0) as usize);
        let mut region = Cells::new(dims);
        let mut out = Vec::new();
        for part in &job.parts {
            let m = part.min.map(|x| f64::from(x as f32));
            let mx = part.max.map(|x| f64::from(x as f32));
            if !(0..3).all(|a| mx[a] - m[a] <= extent[a]) {
                continue;
            }
            let grid = voxelize(m, mx, extent, n, v);
            let size = [
                (grid.hi[0] - grid.lo[0] + 1) as i64,
                (grid.hi[1] - grid.lo[1] + 1) as i64,
                (grid.hi[2] - grid.lo[2] + 1) as i64,
            ];
            let occupied: Vec<[usize; 3]> =
                grid.cells.each().filter(|u| grid.cells.get(*u)).collect();
            let Some(pos) = first_fit(&region, &axes, size, grid.lo, &occupied) else {
                continue;
            };
            let off = [
                pos[0] - grid.lo[0] as i64,
                pos[1] - grid.lo[1] as i64,
                pos[2] - grid.lo[2] as i64,
            ];
            let grown = if n >= 1 {
                grow(&grid.cells, n, e, v)
            } else {
                grid.cells.clone()
            };
            for u in grown.each() {
                if !grown.get(u) {
                    continue;
                }
                let w = [
                    u[0] as i64 + off[0],
                    u[1] as i64 + off[1],
                    u[2] as i64 + off[2],
                ];
                if region.contains(w) {
                    region.set([w[0] as usize, w[1] as usize, w[2] as usize], true);
                }
            }
            let mut t = [0.0; 3];
            for a in 0..3 {
                let c = (pos[a] as f64) * v + axes[a].origin;
                let r = (grid.lo[a] as f64) * v + grid.origin[a];
                t[a] = c - r;
            }
            t[2] = floor_snap(rmin[2], m[2], t[2]);
            for x in &mut t {
                if x.abs() < IDENTITY_SNAP {
                    *x = 0.0;
                }
            }
            out.push((part.item, t));
        }
        out
    }
}

/// The first free position, X fastest, then Y, then Z.
fn first_fit(
    region: &Cells,
    axes: &[RegionAxis; 3],
    size: [i64; 3],
    lowest: [usize; 3],
    occupied: &[[usize; 3]],
) -> Option<[i64; 3]> {
    let last = [
        axes[0].hi - size[0],
        axes[1].hi - size[1],
        axes[2].hi - size[2],
    ];
    if (0..3).any(|a| last[a] < axes[a].lo) {
        return None;
    }
    for z in axes[2].lo..=last[2] {
        for y in axes[1].lo..=last[1] {
            for x in axes[0].lo..=last[0] {
                let pos = [x, y, z];
                let clear = occupied.iter().all(|u| {
                    let w = [
                        u[0] as i64 + pos[0] - lowest[0] as i64,
                        u[1] as i64 + pos[1] - lowest[1] as i64,
                        u[2] as i64 + pos[2] - lowest[2] as i64,
                    ];
                    !(region.contains(w)
                        && region.get([w[0] as usize, w[1] as usize, w[2] as usize]))
                });
                if clear {
                    return Some(pos);
                }
            }
        }
    }
    None
}

/// Lifts a part whose bottom ends below the region floor: up to five corrections, each
/// re-measuring the bottom with the latest shift and adding the original one.
fn floor_snap(zmin: f64, part_min_z: f64, dz: f64) -> f64 {
    let mut bottom = part_min_z + dz;
    if !(zmin > bottom) {
        return dz;
    }
    let mut dz2 = dz;
    for i in 0..5 {
        dz2 = ((zmin - bottom) + (i as f64) * f64::EPSILON) + dz;
        bottom = part_min_z + dz2;
        if zmin <= bottom {
            break;
        }
    }
    dz2
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::arrange::solver::{BoxPart, engine_parameters};

    fn job(parts: &[([f64; 3], [f64; 3])], region_max: [f64; 3]) -> BoxPackingJob {
        BoxPackingJob {
            parts: parts
                .iter()
                .enumerate()
                .map(|(item, (min, max))| BoxPart {
                    item,
                    min: *min,
                    max: *max,
                })
                .collect(),
            region_min: [0.0; 3],
            region_max,
            // 1 cm spacing: s = 10 mm, v = 5 mm, two spacing cells.
            params: engine_parameters(1.0),
        }
    }

    #[test]
    fn first_fit_keeps_the_spacing_cells() {
        let out = VoxelBoxPacker.pack(&job(
            &[
                ([0.0, 0.0, 0.0], [40.0, 40.0, 20.0]),
                ([200.0, 0.0, 0.0], [240.0, 40.0, 20.0]),
            ],
            [100.0, 50.0, 100.0],
        ));
        assert_eq!(out, vec![(0, [0.0, 0.0, 0.0]), (1, [-150.0, 0.0, 0.0])]);
    }

    #[test]
    fn partial_cells_are_centred() {
        let out = VoxelBoxPacker.pack(&job(
            &[
                ([0.0, 0.0, 0.0], [42.0, 40.0, 21.0]),
                ([200.0, 0.0, 0.0], [242.0, 40.0, 21.0]),
            ],
            [103.0, 50.0, 100.0],
        ));
        assert_eq!(out, vec![(0, [3.0, 0.0, 0.0]), (1, [-142.0, 0.0, 0.0])]);
    }

    #[test]
    fn parts_are_never_turned() {
        let out = VoxelBoxPacker.pack(&job(
            &[
                ([0.0, 0.0, 0.0], [60.0, 40.0, 20.0]),
                ([0.0, 0.0, 0.0], [40.0, 60.0, 20.0]),
            ],
            [100.0, 50.0, 100.0],
        ));
        assert_eq!(out, vec![(0, [0.0, 0.0, 0.0])]);
    }

    #[test]
    fn a_part_needs_whole_cells() {
        // 48 mm gives nine 5 mm cells; a 46 mm part needs ten.
        let out = VoxelBoxPacker.pack(&job(
            &[([0.0, 0.0, 0.0], [40.0, 46.0, 20.0])],
            [100.0, 48.0, 100.0],
        ));
        assert!(out.is_empty());
    }
}
