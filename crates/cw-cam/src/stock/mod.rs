//! Stock removal: the stock as a dexel grid (material intervals along vertical rays through the
//! centres of a regular XY grid of cells), cut by a revolved tool swept along toolpath moves,
//! with the volume before and after, the volume each move removes, and the contacts of the
//! non-cutting parts (and of rapid moves) with the stock.
//!
//! Volumes and removal depend on the grid resolution, as in any dexel engine: a cell's whole
//! area takes the material of the ray through its centre.

pub mod compare;
pub mod playback;
pub mod profile;

use crate::toolpath::{Move, MoveKind, Toolpath};
pub use profile::{Frustum, ToolPart, ToolProfile};

/// A dexel grid stock.
#[derive(Clone, Debug, PartialEq)]
pub struct DexelStock {
    /// Corner of the grid (lowest x and y of the first cell).
    pub origin: [f64; 2],
    /// Cell size.
    pub cell: f64,
    /// Cells along x.
    pub nx: usize,
    /// Cells along y.
    pub ny: usize,
    /// Per cell (x fastest), the material intervals along z, sorted and disjoint.
    pub rays: Vec<Vec<(f64, f64)>>,
}

/// What a contact with the stock was made with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactKind {
    /// The cutter during a rapid move (cutting during rapids off).
    RapidCutter,
    /// The shaft.
    Shaft,
    /// The holder.
    Holder,
}

/// A contact of the tool with the stock.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    /// Index of the move.
    pub move_index: usize,
    /// What touched the stock.
    pub kind: ContactKind,
    /// The volume of stock the part overlapped at the first position where it touched.
    pub depth: f64,
}

/// Options of a stock-removal run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutOptions {
    /// Rapid moves remove material instead of reporting a contact.
    pub cut_during_rapid: bool,
    /// Check the shaft and holder against the stock.
    pub check_collisions: bool,
    /// Arc linearisation tolerance.
    pub tolerance: f64,
    /// Overlaps thinner than this along a ray are ignored.
    pub min_overlap: f64,
}

impl Default for CutOptions {
    fn default() -> Self {
        CutOptions {
            cut_during_rapid: false,
            check_collisions: true,
            tolerance: 1e-4,
            min_overlap: 1e-6,
        }
    }
}

/// The result of cutting a toolpath.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CutReport {
    /// The volume each move removed.
    pub removed: Vec<f64>,
    /// The contacts, in move order (one per move and kind).
    pub contacts: Vec<Contact>,
}

impl DexelStock {
    /// An empty grid covering `[min, max]` in x and y with square cells of the given size.
    #[must_use]
    pub fn empty(min: [f64; 2], max: [f64; 2], cell: f64) -> Self {
        let nx = (((max[0] - min[0]) / cell).ceil() as usize).max(1);
        let ny = (((max[1] - min[1]) / cell).ceil() as usize).max(1);
        DexelStock {
            origin: min,
            cell,
            nx,
            ny,
            rays: vec![Vec::new(); nx * ny],
        }
    }

    /// A box stock.
    #[must_use]
    pub fn from_box(min: [f64; 3], max: [f64; 3], cell: f64) -> Self {
        let mut s = Self::empty([min[0], min[1]], [max[0], max[1]], cell);
        for j in 0..s.ny {
            for i in 0..s.nx {
                let (x, y) = s.center(i, j);
                if x <= max[0] && y <= max[1] {
                    s.rays[j * s.nx + i] = vec![(min[2], max[2])];
                }
            }
        }
        s
    }

    /// A cylinder stock along z.
    #[must_use]
    pub fn from_cylinder(center: [f64; 2], radius: f64, z: (f64, f64), cell: f64) -> Self {
        let mut s = Self::empty(
            [center[0] - radius, center[1] - radius],
            [center[0] + radius, center[1] + radius],
            cell,
        );
        for j in 0..s.ny {
            for i in 0..s.nx {
                let (x, y) = s.center(i, j);
                if (x - center[0]).hypot(y - center[1]) <= radius {
                    s.rays[j * s.nx + i] = vec![z];
                }
            }
        }
        s
    }

    /// A stock from a closed triangle mesh: each ray keeps the parts inside the mesh (by the
    /// parity of its crossings).
    #[must_use]
    pub fn from_mesh(triangles: &[[[f64; 3]; 3]], cell: f64) -> Self {
        let mut min = [f64::INFINITY; 2];
        let mut max = [f64::NEG_INFINITY; 2];
        for t in triangles {
            for p in t {
                min[0] = min[0].min(p[0]);
                min[1] = min[1].min(p[1]);
                max[0] = max[0].max(p[0]);
                max[1] = max[1].max(p[1]);
            }
        }
        Self::rasterize(Self::empty(min, max, cell), triangles)
    }

    /// Sample a closed target mesh at this stock's ray centres. Material outside
    /// the XY footprint is excluded.
    #[must_use]
    pub fn mesh_on_grid(&self, triangles: &[[[f64; 3]; 3]]) -> Self {
        Self::rasterize(
            Self {
                origin: self.origin,
                cell: self.cell,
                nx: self.nx,
                ny: self.ny,
                rays: vec![Vec::new(); self.rays.len()],
            },
            triangles,
        )
    }

    fn rasterize(mut s: Self, triangles: &[[[f64; 3]; 3]]) -> Self {
        let mut hits: Vec<Vec<f64>> = vec![Vec::new(); s.nx * s.ny];
        for t in triangles {
            let tmin = [
                t[0][0].min(t[1][0]).min(t[2][0]),
                t[0][1].min(t[1][1]).min(t[2][1]),
            ];
            let tmax = [
                t[0][0].max(t[1][0]).max(t[2][0]),
                t[0][1].max(t[1][1]).max(t[2][1]),
            ];
            let (i0, j0) = s.cell_of(tmin[0], tmin[1]);
            let (i1, j1) = s.cell_of(tmax[0], tmax[1]);
            for j in j0..=j1 {
                for i in i0..=i1 {
                    let (x, y) = s.center(i, j);
                    if let Some(z) = vertical_hit(t, x, y) {
                        hits[j * s.nx + i].push(z);
                    }
                }
            }
        }
        for (k, mut h) in hits.into_iter().enumerate() {
            h.sort_by(f64::total_cmp);
            h.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
            s.rays[k] = h
                .as_chunks::<2>()
                .0
                .iter()
                .map(|c| (c[0], c[1]))
                .filter(|(a, b)| b > a)
                .collect();
        }
        s
    }

    /// Add each solid on this grid independently. Overlapping parts of
    /// separate solids are material even when a ray crosses both shells.
    pub(crate) fn add_solid(&mut self, triangles: &[[[f64; 3]; 3]]) {
        let solid = self.mesh_on_grid(triangles);
        for (ray, mut spans) in self.rays.iter_mut().zip(solid.rays) {
            if !spans.is_empty() {
                spans.append(ray);
                *ray = union(spans);
            }
        }
    }

    /// The centre of a cell.
    #[must_use]
    pub fn center(&self, i: usize, j: usize) -> (f64, f64) {
        (
            self.origin[0] + (i as f64 + 0.5) * self.cell,
            self.origin[1] + (j as f64 + 0.5) * self.cell,
        )
    }

    /// The cell containing a point, clamped to the grid.
    #[must_use]
    pub fn cell_of(&self, x: f64, y: f64) -> (usize, usize) {
        let i = ((x - self.origin[0]) / self.cell).floor();
        let j = ((y - self.origin[1]) / self.cell).floor();
        (
            (i.max(0.0) as usize).min(self.nx - 1),
            (j.max(0.0) as usize).min(self.ny - 1),
        )
    }

    /// The material volume.
    #[must_use]
    pub fn volume(&self) -> f64 {
        let area = self.cell * self.cell;
        self.rays
            .iter()
            .map(|r| r.iter().map(|(a, b)| b - a).sum::<f64>())
            .sum::<f64>()
            * area
    }

    /// The material height range.
    #[must_use]
    pub fn z_range(&self) -> Option<(f64, f64)> {
        let lo = self
            .rays
            .iter()
            .filter_map(|r| r.first().map(|x| x.0))
            .reduce(f64::min)?;
        let hi = self
            .rays
            .iter()
            .filter_map(|r| r.last().map(|x| x.1))
            .reduce(f64::max)?;
        Some((lo, hi))
    }

    /// Cuts a toolpath with a tool, from the toolpath's start position.
    pub fn cut_toolpath(
        &mut self,
        tool: &ToolProfile,
        toolpath: &Toolpath,
        options: &CutOptions,
    ) -> CutReport {
        let mut report = CutReport::default();
        let mut from = toolpath.start;
        let mut axis = toolpath
            .moves
            .first()
            .map_or([0.0, 0.0, 1.0], |m| m.tool_axis);
        for (index, m) in toolpath.moves.iter().enumerate() {
            let removed = self.cut_move(tool, index, from, axis, m, options, &mut report.contacts);
            report.removed.push(removed);
            from = m.target;
            axis = m.tool_axis;
        }
        report
    }

    /// Returns the volume removed by one move from `from` (tool axis `axis` there) to the move's target.
    #[allow(clippy::too_many_arguments)]
    pub fn cut_move(
        &mut self,
        tool: &ToolProfile,
        index: usize,
        from: [f64; 3],
        axis: [f64; 3],
        m: &Move,
        options: &CutOptions,
        contacts: &mut Vec<Contact>,
    ) -> f64 {
        let mut removed = 0.;
        let positions = sample_move(from, axis, m, self.cell * 0.5, options.tolerance);
        let rapid = m.kind == MoveKind::Rapid;
        let cutting = !rapid || options.cut_during_rapid;
        let mut seen: Vec<ContactKind> = Vec::new();
        for (tip, ax) in positions {
            if options.check_collisions {
                for (kind, parts) in [
                    (ContactKind::Shaft, &[ToolPart::Shaft][..]),
                    (ContactKind::Holder, &[ToolPart::Holder][..]),
                ] {
                    if !seen.contains(&kind) {
                        let d = self.overlap(tool, parts, tip, ax, options.min_overlap);
                        if d > 0.0 {
                            seen.push(kind);
                            contacts.push(Contact {
                                move_index: index,
                                kind,
                                depth: d,
                            });
                        }
                    }
                }
            }
            if cutting {
                removed += self.remove(tool, &[ToolPart::Cutter], tip, ax);
            } else if !seen.contains(&ContactKind::RapidCutter) {
                let d = self.overlap(tool, &[ToolPart::Cutter], tip, ax, options.min_overlap);
                if d > 0.0 {
                    seen.push(ContactKind::RapidCutter);
                    contacts.push(Contact {
                        move_index: index,
                        kind: ContactKind::RapidCutter,
                        depth: d,
                    });
                }
            }
        }
        removed
    }

    /// The cells under a placed tool part set, and per cell the tool's intervals along z.
    fn tool_rays(
        &self,
        tool: &ToolProfile,
        parts: &[ToolPart],
        tip: [f64; 3],
        axis: [f64; 3],
    ) -> Vec<(usize, Vec<(f64, f64)>)> {
        let frusta: Vec<&Frustum> = tool
            .frusta
            .iter()
            .filter(|f| parts.contains(&f.part))
            .collect();
        if frusta.is_empty() {
            return Vec::new();
        }
        // Bounding box in XY of the placed frusta.
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for f in &frusta {
            for (h, r) in [(f.h0, f.r0), (f.h1, f.r1)] {
                let c = [tip[0] + axis[0] * h, tip[1] + axis[1] * h];
                for k in 0..2 {
                    let e = r * (1.0 - axis[k] * axis[k]).max(0.0).sqrt();
                    lo[k] = lo[k].min(c[k] - e);
                    hi[k] = hi[k].max(c[k] + e);
                }
            }
        }
        if hi[0] < self.origin[0]
            || hi[1] < self.origin[1]
            || lo[0] > self.origin[0] + self.nx as f64 * self.cell
            || lo[1] > self.origin[1] + self.ny as f64 * self.cell
        {
            return Vec::new();
        }
        let (i0, j0) = self.cell_of(lo[0], lo[1]);
        let (i1, j1) = self.cell_of(hi[0], hi[1]);
        let mut out = Vec::new();
        for j in j0..=j1 {
            for i in i0..=i1 {
                let (x, y) = self.center(i, j);
                let mut ivs: Vec<(f64, f64)> = Vec::new();
                for f in &frusta {
                    if let Some(iv) =
                        profile::line_frustum([x, y, 0.0], [0.0, 0.0, 1.0], tip, axis, f)
                    {
                        ivs.push(iv);
                    }
                }
                if !ivs.is_empty() {
                    out.push((j * self.nx + i, union(ivs)));
                }
            }
        }
        out
    }

    /// Removes a placed tool part set.
    fn remove(
        &mut self,
        tool: &ToolProfile,
        parts: &[ToolPart],
        tip: [f64; 3],
        axis: [f64; 3],
    ) -> f64 {
        let mut length = 0.;
        for (k, ivs) in self.tool_rays(tool, parts, tip, axis) {
            if self.rays[k].is_empty() {
                continue;
            }
            for iv in ivs {
                length += subtract(&mut self.rays[k], iv);
            }
        }
        length * self.cell * self.cell
    }

    /// The stock volume a placed tool part set overlaps.
    fn overlap(
        &self,
        tool: &ToolProfile,
        parts: &[ToolPart],
        tip: [f64; 3],
        axis: [f64; 3],
        min: f64,
    ) -> f64 {
        let mut total = 0.0;
        for (k, ivs) in self.tool_rays(tool, parts, tip, axis) {
            for &(a, b) in &self.rays[k] {
                for &(c, d) in &ivs {
                    let o = b.min(d) - a.max(c);
                    if o > min {
                        total += o;
                    }
                }
            }
        }
        total * self.cell * self.cell
    }

    /// A closed triangle mesh of the stock: every dexel as a column of the cell's footprint,
    /// with the side faces only where the neighbouring column does not cover them.
    #[must_use]
    pub fn to_mesh(&self) -> Vec<[[f64; 3]; 3]> {
        let mut tris = Vec::new();
        let quad =
            |tris: &mut Vec<[[f64; 3]; 3]>, a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
                tris.push([a, b, c]);
                tris.push([a, c, d]);
            };
        for j in 0..self.ny {
            for i in 0..self.nx {
                let x0 = self.origin[0] + i as f64 * self.cell;
                let y0 = self.origin[1] + j as f64 * self.cell;
                let (x1, y1) = (x0 + self.cell, y0 + self.cell);
                for &(z0, z1) in &self.rays[j * self.nx + i] {
                    quad(
                        &mut tris,
                        [x0, y0, z1],
                        [x1, y0, z1],
                        [x1, y1, z1],
                        [x0, y1, z1],
                    );
                    quad(
                        &mut tris,
                        [x0, y0, z0],
                        [x0, y1, z0],
                        [x1, y1, z0],
                        [x1, y0, z0],
                    );
                    let sides: [(i64, i64, [[f64; 2]; 2]); 4] = [
                        (1, 0, [[x1, y0], [x1, y1]]),
                        (-1, 0, [[x0, y1], [x0, y0]]),
                        (0, 1, [[x1, y1], [x0, y1]]),
                        (0, -1, [[x0, y0], [x1, y0]]),
                    ];
                    for (di, dj, e) in sides {
                        let ni = i as i64 + di;
                        let nj = j as i64 + dj;
                        let neighbour: &[(f64, f64)] =
                            if ni < 0 || nj < 0 || ni >= self.nx as i64 || nj >= self.ny as i64 {
                                &[]
                            } else {
                                &self.rays[nj as usize * self.nx + ni as usize]
                            };
                        let mut exposed = vec![(z0, z1)];
                        for &n in neighbour {
                            let mut next = Vec::new();
                            for iv in exposed {
                                let mut v = vec![iv];
                                subtract(&mut v, n);
                                next.extend(v);
                            }
                            exposed = next;
                        }
                        for (a, b) in exposed {
                            quad(
                                &mut tris,
                                [e[0][0], e[0][1], a],
                                [e[1][0], e[1][1], a],
                                [e[1][0], e[1][1], b],
                                [e[0][0], e[0][1], b],
                            );
                        }
                    }
                }
            }
        }
        tris
    }
}

/// The z where the vertical line through (x, y) meets a triangle.
fn vertical_hit(t: &[[f64; 3]; 3], x: f64, y: f64) -> Option<f64> {
    let (a, b, c) = (t[0], t[1], t[2]);
    let d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1]);
    if d.abs() < 1e-18 {
        return None;
    }
    let l1 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / d;
    let l2 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / d;
    let l3 = 1.0 - l1 - l2;
    // Closed edges: a ray through an edge two triangles share hits both, and the caller
    // merges the equal hits.
    if l1 < 0.0 || l2 < 0.0 || l3 < 0.0 {
        return None;
    }
    Some(l1 * a[2] + l2 * b[2] + l3 * c[2])
}

/// Removes an interval from a sorted, disjoint interval list.
fn subtract(ivs: &mut Vec<(f64, f64)>, (c, d): (f64, f64)) -> f64 {
    if d <= c {
        return 0.;
    }
    let first = ivs.partition_point(|&(_, b)| b <= c);
    let end = ivs.partition_point(|&(a, _)| a < d);
    if first >= end {
        return 0.;
    }
    let removed = ivs[first..end]
        .iter()
        .map(|&(a, b)| b.min(d) - a.max(c))
        .sum();
    let lo = ivs[first].0;
    let hi = ivs[end - 1].1;
    let left = (lo < c).then_some((lo, c));
    let right = (hi > d).then_some((d, hi));
    ivs.splice(first..end, left.into_iter().chain(right));
    removed
}

/// The union of intervals, sorted and disjoint.
fn union(mut ivs: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    ivs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(ivs.len());
    for (a, b) in ivs {
        match out.last_mut() {
            Some(last) if a <= last.1 => last.1 = last.1.max(b),
            _ => out.push((a, b)),
        }
    }
    out
}

/// Tool positions along a move, no further apart than `step` (the end included, the start
/// included as well), with the tool axis interpolated and normalised. Arcs are followed in
/// their plane (XY, about the centre) with the height interpolated, at no more than the
/// chord tolerance.
fn sample_move(
    from: [f64; 3],
    axis: [f64; 3],
    m: &Move,
    step: f64,
    tolerance: f64,
) -> Vec<([f64; 3], [f64; 3])> {
    let to = m.target;
    let lerp_axis = |t: f64| {
        let a = [
            axis[0] + (m.tool_axis[0] - axis[0]) * t,
            axis[1] + (m.tool_axis[1] - axis[1]) * t,
            axis[2] + (m.tool_axis[2] - axis[2]) * t,
        ];
        let n = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        if n > 0.0 {
            [a[0] / n, a[1] / n, a[2] / n]
        } else {
            [0.0, 0.0, 1.0]
        }
    };
    match m.kind {
        MoveKind::Rapid | MoveKind::Linear => {
            let len =
                ((to[0] - from[0]).powi(2) + (to[1] - from[1]).powi(2) + (to[2] - from[2]).powi(2))
                    .sqrt();
            let turn = (axis[0] - m.tool_axis[0]).abs()
                + (axis[1] - m.tool_axis[1]).abs()
                + (axis[2] - m.tool_axis[2]).abs();
            let n = ((len / step).ceil() as usize).max(if turn > 0.0 { 16 } else { 1 });
            (0..=n)
                .map(|k| {
                    let t = k as f64 / n as f64;
                    (
                        [
                            from[0] + (to[0] - from[0]) * t,
                            from[1] + (to[1] - from[1]) * t,
                            from[2] + (to[2] - from[2]) * t,
                        ],
                        lerp_axis(t),
                    )
                })
                .collect()
        }
        MoveKind::Arc { center, clockwise } => {
            let r0 = (from[0] - center[0]).hypot(from[1] - center[1]);
            let r1 = (to[0] - center[0]).hypot(to[1] - center[1]);
            let a0 = (from[1] - center[1]).atan2(from[0] - center[0]);
            let a1 = (to[1] - center[1]).atan2(to[0] - center[0]);
            let mut sweep = a1 - a0;
            let tau = std::f64::consts::TAU;
            if clockwise {
                while sweep >= 0.0 {
                    sweep -= tau;
                }
            } else {
                while sweep <= 0.0 {
                    sweep += tau;
                }
            }
            let r = r0.max(r1).max(1e-12);
            let by_step = ((r * sweep.abs()).hypot(r1 - r0).hypot(to[2] - from[2]) / step).ceil();
            let by_tol = if tolerance > 0.0 && tolerance < r {
                (sweep.abs() / (4.0 * (0.5 * tolerance / r).sqrt().asin())).ceil()
            } else {
                1.0
            };
            let n = (by_step.max(by_tol) as usize).max(1);
            (0..=n)
                .map(|k| {
                    let t = k as f64 / n as f64;
                    let a = a0 + sweep * t;
                    let rr = r0 + (r1 - r0) * t;
                    (
                        [
                            center[0] + rr * a.cos(),
                            center[1] + rr * a.sin(),
                            from[2] + (to[2] - from[2]) * t,
                        ],
                        lerp_axis(t),
                    )
                })
                .collect()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tool::{Segment, ToolGeometry, ToolType};

    fn flat(d: f64, flute: f64) -> ToolProfile {
        ToolProfile::from_geometry(
            ToolType::FlatEndMill,
            &ToolGeometry {
                cutter_diameter: d,
                flute_length: flute,
                body_length: flute + 1.0,
                shaft_diameter: d,
                holder_sections: vec![Segment {
                    height: 2.0,
                    lower_diameter: 3.0,
                    upper_diameter: 3.0,
                }],
                ..ToolGeometry::default()
            },
        )
    }

    fn lin(t: [f64; 3]) -> Move {
        Move {
            kind: MoveKind::Linear,
            target: t,
            tool_axis: [0.0, 0.0, 1.0],
            feed: 1000.0,
            movement: 0,
        }
    }

    #[test]
    fn box_volume_is_exact_on_aligned_grids() {
        let s = DexelStock::from_box([0.0, 0.0, 0.0], [6.0, 4.0, 2.0], 0.05);
        assert!((s.volume() - 48.0).abs() < 1e-9);
        let c = DexelStock::from_cylinder([0.0, 0.0], 1.0, (0.0, 1.0), 0.01);
        assert!((c.volume() - std::f64::consts::PI).abs() / std::f64::consts::PI < 2e-3);
    }

    #[test]
    fn a_facing_pass_removes_the_top_layer() {
        let mut s = DexelStock::from_box([0.0, 0.0, 0.0], [6.0, 4.0, 2.0], 0.05);
        let tool = flat(1.0, 2.0);
        let mut tp = Toolpath {
            start: [-1.0, 0.0, 1.5],
            ..Toolpath::default()
        };
        // Zigzag at z = 1.5 covering the whole top with overlap.
        let mut y = 0.0;
        let mut dir = 1.0;
        while y <= 4.0 + 1e-9 {
            tp.moves
                .push(lin([if dir > 0.0 { -1.0 } else { 7.0 }, y, 1.5]));
            tp.moves
                .push(lin([if dir > 0.0 { 7.0 } else { -1.0 }, y, 1.5]));
            y += 0.4;
            dir = -dir;
        }
        let r = s.cut_toolpath(&tool, &tp, &CutOptions::default());
        assert!((s.volume() - 36.0).abs() < 1e-6, "{}", s.volume());
        let removed: f64 = r.removed.iter().sum();
        assert!((removed - 12.0).abs() < 1e-6);
        assert!(r.contacts.is_empty());
        assert_eq!(s.z_range(), Some((0.0, 1.5)));
    }

    #[test]
    fn plunges_and_holder_contact() {
        let mut s = DexelStock::from_box([0.0, 0.0, 0.0], [6.0, 4.0, 2.0], 0.02);
        let tool = flat(1.0, 1.0);
        let tp = Toolpath {
            start: [3.0, 2.0, 3.0],
            moves: vec![
                lin([3.0, 2.0, 0.5]),
                lin([3.0, 2.0, -0.2]),
                lin([4.0, 2.0, -0.2]),
            ],
            ..Toolpath::default()
        };
        let r = s.cut_toolpath(&tool, &tp, &CutOptions::default());
        let kinds: Vec<(usize, ContactKind)> =
            r.contacts.iter().map(|c| (c.move_index, c.kind)).collect();
        // The plunge cuts its own way: the shaft follows in the hole. Deeper, the holder
        // (diameter 3 from 2 cm above the tip) reaches the top; the side move starts with the
        // holder still down and then drags the shaft through uncut stock above the flutes.
        assert_eq!(
            kinds,
            vec![
                (1, ContactKind::Holder),
                (2, ContactKind::Holder),
                (2, ContactKind::Shaft)
            ]
        );
        let hole = std::f64::consts::PI * 0.25 * 1.5;
        assert!(
            (r.removed[0] - hole).abs() / hole < 0.02,
            "{}",
            r.removed[0]
        );
    }

    #[test]
    fn rapid_into_stock_is_a_contact_not_a_cut() {
        let mut s = DexelStock::from_box([0.0, 0.0, 0.0], [6.0, 4.0, 2.0], 0.05);
        let tool = flat(1.0, 2.0);
        let mut m = lin([3.0, 2.0, 1.0]);
        m.kind = MoveKind::Rapid;
        let tp = Toolpath {
            start: [3.0, 2.0, 3.0],
            moves: vec![m],
            ..Toolpath::default()
        };
        let r = s.cut_toolpath(&tool, &tp, &CutOptions::default());
        assert_eq!(r.contacts[0].kind, ContactKind::RapidCutter);
        assert_eq!(r.removed[0], 0.0);
        let mut s2 = DexelStock::from_box([0.0, 0.0, 0.0], [6.0, 4.0, 2.0], 0.05);
        let r = s2.cut_toolpath(
            &tool,
            &tp,
            &CutOptions {
                cut_during_rapid: true,
                ..CutOptions::default()
            },
        );
        assert!(r.removed[0] > 0.0);
    }

    #[test]
    fn arcs_and_tilted_tools_cut() {
        let mut s = DexelStock::from_box([-3.0, -3.0, 0.0], [3.0, 3.0, 1.0], 0.02);
        let tool = flat(0.4, 2.0);
        let tp = Toolpath {
            start: [2.0, 0.0, 0.5],
            moves: vec![Move {
                kind: MoveKind::Arc {
                    center: [0.0, 0.0, 0.5],
                    clockwise: false,
                },
                target: [2.0, 0.0, 0.5],
                tool_axis: [0.0, 0.0, 1.0],
                feed: 500.0,
                movement: 0,
            }],
            ..Toolpath::default()
        };
        let r = s.cut_toolpath(&tool, &tp, &CutOptions::default());
        // A full circle groove: annulus 1.8..2.2, depth 0.5.
        let exact = std::f64::consts::PI * (2.2f64.powi(2) - 1.8f64.powi(2)) * 0.5;
        assert!(
            (r.removed[0] - exact).abs() / exact < 0.02,
            "{} {exact}",
            r.removed[0]
        );

        let mut t = DexelStock::from_box([-2.0, -2.0, 0.0], [2.0, 2.0, 2.0], 0.02);
        let side = Toolpath {
            start: [0.0, -3.0, 1.0],
            moves: vec![Move {
                kind: MoveKind::Linear,
                target: [0.0, 3.0, 1.0],
                tool_axis: [1.0, 0.0, 0.0],
                feed: 500.0,
                movement: 0,
            }],
            ..Toolpath::default()
        };
        let r = t.cut_toolpath(
            &tool,
            &Toolpath {
                moves: vec![Move {
                    tool_axis: [1.0, 0.0, 0.0],
                    ..side.moves[0]
                }],
                ..side
            },
            &CutOptions {
                check_collisions: false,
                ..CutOptions::default()
            },
        );
        // A horizontal tool along +x with its tip at x = 0: the flutes span x 0..2 at radius
        // 0.2 about z = 1, so each y slice loses a 2 x 0.4 rectangle over the 4 cm of stock.
        let exact = 0.4 * 2.0 * 4.0;
        assert!(
            (r.removed[0] - exact).abs() / exact < 0.05,
            "{} {exact}",
            r.removed[0]
        );
    }

    #[test]
    fn mesh_stock_and_export_keep_the_volume() {
        let s = DexelStock::from_box([0.0, 0.0, 0.0], [1.0, 1.0, 1.0], 0.25);
        let mesh = s.to_mesh();
        let back = DexelStock::from_mesh(&mesh, 0.25);
        assert!((back.volume() - 1.0).abs() < 1e-9, "{}", back.volume());
        // Divergence theorem on the exported mesh.
        let v: f64 = mesh
            .iter()
            .map(|t| {
                let (a, b, c) = (t[0], t[1], t[2]);
                (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                    + a[2] * (b[0] * c[1] - b[1] * c[0]))
                    / 6.0
            })
            .sum();
        assert!((v - 1.0).abs() < 1e-9, "{v}");
    }

    #[test]
    fn interval_volume_counts_only_material_and_helix_respects_vertical_step() {
        let mut ray = vec![(0., 1.), (2., 3.), (4., 5.)];
        assert_eq!(subtract(&mut ray, (0.5, 4.25)), 1.75);
        assert_eq!(ray, vec![(0., 0.5), (4.25, 5.)]);
        assert_eq!(subtract(&mut ray, (0.5, 4.25)), 0.);
        assert_eq!(subtract(&mut ray, (0.125, 0.375)), 0.25);
        assert_eq!(ray, vec![(0., 0.125), (0.375, 0.5), (4.25, 5.)]);
        let mut m = lin([0.01, 0., -5.]);
        m.kind = MoveKind::Arc {
            center: [0., 0., 0.],
            clockwise: false,
        };
        let samples = sample_move([0.01, 0., 0.], m.tool_axis, &m, 0.1, 0.001);
        assert!(
            samples
                .windows(2)
                .all(|p| (p[0].0[2] - p[1].0[2]).abs() <= 0.1)
        );
    }

    #[test]
    fn playback_stops_on_contacts_and_recuts_from_uncut_stock() -> crate::CamResult<()> {
        let stock = DexelStock::from_box([0.; 3], [2.; 3], 0.1);
        let mut rapid = lin([1., 1., 1.]);
        rapid.kind = MoveKind::Rapid;
        let passes = [(7, rapid), (12, lin([1., 1., 0.5]))]
            .into_iter()
            .map(|(id, m)| playback::Pass {
                id,
                tool: flat(1., 3.),
                path: Toolpath {
                    start: [1., 1., 3.],
                    moves: vec![m],
                    ..Toolpath::default()
                },
            })
            .collect();
        let mut sim = playback::Playback::new(stock, passes, CutOptions::default())?;
        assert_eq!(sim.seek(2, true)?, 1);
        assert_eq!(sim.steps()[0].contacts[0].kind, ContactKind::RapidCutter);
        assert_eq!(sim.current(), sim.initial());
        assert_eq!(sim.seek(2, true)?, 2);
        assert_eq!((sim.steps()[1].operation, sim.steps()[1].index), (12, 0));
        let result = sim.current().clone();
        let steps = sim.steps().to_vec();
        assert!(sim.seek(3, false).is_err());
        assert_eq!(sim.steps(), steps);
        sim.seek(0, false)?;
        assert_eq!(sim.current(), sim.initial());
        sim.seek(2, false)?;
        assert_eq!(sim.steps(), steps);
        sim.recalculate(CutOptions {
            cut_during_rapid: true,
            ..CutOptions::default()
        });
        assert!(sim.steps()[0].removed > 0.);
        assert!(sim.steps()[0].contacts.is_empty());
        assert_eq!(sim.current(), &result);
        assert!(
            (sim.initial().volume()
                - result.volume()
                - sim.steps().iter().map(|s| s.removed).sum::<f64>())
            .abs()
                < 1e-9
        );
        Ok(())
    }

    #[test]
    fn playback_uses_the_union_of_selected_stock_and_the_setup_offsets() -> crate::CamResult<()> {
        use crate::{document::CamDocument, enums::OperationTypes, model::InMemoryModel};
        use cw_math::Point3;
        let mut model = InMemoryModel::new();
        let mut doc = CamDocument::new();
        let mut input = doc.create_setup_input(OperationTypes::MillingOperation);
        let part = model.add_box_body("part", Point3::new(0., 0., 0.), Point3::new(4., 2., 1.));
        input.models.push(part.clone());
        let setup = doc.add_setup(input.clone())?;
        assert!(doc.simulation_stock(setup, &model, 0).is_err());
        assert!(doc.simulation_stock(setup, &model, 513).is_err());
        let initial = doc.simulation_stock(setup, &model, 42)?;
        assert_eq!(initial.origin, [-0.1, -0.1]);
        assert!((initial.volume() - 4.2 * 2.2 * 1.1).abs() < 1e-8);
        let second =
            model.add_box_body("second", Point3::new(2., 0., 0.5), Point3::new(6., 2., 1.5));
        input.set_stock_solids(vec![part, second.clone()]);
        let setup = doc.add_setup(input)?;
        let solid = doc.simulation_stock(setup, &model, 60)?;
        assert!((solid.volume() - 14.).abs() < 1e-8);
        let (lo, hi) = solid.z_range().unwrap();
        assert!(lo.abs() < 1e-10 && (hi - 1.5).abs() < 1e-10);
        model.remove(&second);
        assert!(doc.simulation_stock(setup, &model, 60).is_err());
        Ok(())
    }

    #[test]
    fn generated_setup_faces_box_to_model_height() -> crate::CamResult<()> {
        use crate::{
            document::CamDocument, enums::OperationTypes, model::InMemoryModel, tool::Tool,
        };
        use cw_math::Point3;
        let mut model = InMemoryModel::new();
        let mut doc = CamDocument::new();
        let mut input = doc.create_setup_input(OperationTypes::MillingOperation);
        input.models.push(model.add_box_body(
            "part",
            Point3::new(0., 0., 0.),
            Point3::new(4., 2., 1.),
        ));
        let setup = doc.add_setup(input)?;
        let mut face = doc.create_operation_input("face")?;
        let mut tool = Tool::new("flat", ToolType::FlatEndMill);
        tool.geometry.cutter_diameter = 1.;
        tool.geometry.flute_length = 2.;
        tool.geometry.body_length = 3.;
        face.set_tool(tool);
        let op = doc.add_operation(setup, face, &model)?;
        doc.generate_toolpath(&[op], &model)?;
        let initial = DexelStock::from_box([0.; 3], [4., 2., 1.1], 0.1);
        let mut sim = doc.stock_playback(setup, initial.clone(), CutOptions::default())?;
        sim.seek(sim.command_count(), false)?;
        assert!(
            (sim.current().volume() - 8.).abs() < 1e-8,
            "{}",
            sim.current().volume()
        );
        doc.clear_toolpath(&[op])?;
        assert!(
            doc.stock_playback(setup, initial, CutOptions::default())
                .is_err()
        );
        Ok(())
    }
}
