//! 2D facing: contour grouping, boundary slicing and the stepdown/stepover pass layout. The
//! kernel works in millimetres and radians; lengths here are in the kernel unit.

use super::generate::offset_polygon;
use super::movement;
use super::slicer::{BoundarySlicer, SliceSet};

/// One stock contour: its Z and its closed XY polygon.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceContour {
    /// Height of the contour.
    pub z: f64,
    /// Closed polygon (first point repeated at the end or not).
    pub points: Vec<[f64; 2]>,
}

impl FaceContour {
    fn closed_points(&self) -> Vec<[f64; 2]> {
        let mut p = self.points.clone();
        if let (Some(&f), Some(&l)) = (p.first(), p.last())
            && f != l
        {
            p.push(f);
        }
        p
    }
}

/// Evaluated facing parameters (kernel unit lengths, radians).
#[derive(Clone, Debug, PartialEq)]
pub struct FaceParams {
    /// Machining tolerance.
    pub tolerance: f64,
    /// Cutter radius.
    pub cutter_radius: f64,
    /// Corner radius of the cutter.
    pub corner_radius: f64,
    /// Maximum stepover.
    pub maximum_stepover: f64,
    /// Inset of the first and last pass into the machining area.
    pub reduce_machining_area: f64,
    /// Pass extension along the passes.
    pub pass_extension: f64,
    /// Offset applied to the stock contours.
    pub stock_offset: f64,
    /// Drive angle from X.
    pub drive_angle: f64,
    /// Cut from the other side.
    pub from_other_side: bool,
    /// Alternate the side per stepdown.
    pub both_sides: bool,
    /// Choose the drive angle that spans the most.
    pub automatic_direction: bool,
    /// Probe step for the automatic direction.
    pub automatic_direction_probe_sweep: f64,
    /// Stock height is absolute.
    pub stock_height_absolute: bool,
    /// Stock height (relative to the contour unless absolute).
    pub stock_height: f64,
    /// Depth is absolute.
    pub depth_absolute: bool,
    /// Depth (relative to the contour unless absolute).
    pub depth: f64,
    /// Maximum stepdown (0 = one level).
    pub maximum_stepdown: f64,
    /// Even stepdowns.
    pub even_z_steps: bool,
    /// Finishing stepdown (negative = none).
    pub finishing_stepdown: f64,
    /// Extend the passes at the ends.
    pub extend_end_passes: bool,
    /// Spiral ordering of the passes.
    pub link_spiral_ordering: bool,
    /// Axial stock to leave.
    pub axial_stock_to_leave: f64,
    /// Horizontal lead-in radius.
    pub lead_in_radius: f64,
}

impl FaceParams {
    /// The kernel defaults for a cutter radius and tolerance.
    #[must_use]
    pub fn kernel_defaults(cutter_radius: f64, tolerance: f64) -> Self {
        let stepover = cutter_radius / 2.0;
        let maximum_stepdown: f64 = 1.0;
        let safe_distance = (0.25 * maximum_stepdown).max(0.1 * 2.0 * cutter_radius);
        FaceParams {
            tolerance,
            cutter_radius,
            corner_radius: 0.0,
            maximum_stepover: stepover,
            reduce_machining_area: stepover * 0.01,
            pass_extension: 0.0,
            stock_offset: 0.0,
            drive_angle: 0.0,
            from_other_side: false,
            both_sides: false,
            automatic_direction: false,
            automatic_direction_probe_sweep: 1.0_f64.to_radians(),
            stock_height_absolute: false,
            stock_height: 0.0,
            depth_absolute: false,
            depth: 0.0,
            maximum_stepdown,
            even_z_steps: false,
            finishing_stepdown: -1.0,
            extend_end_passes: false,
            link_spiral_ordering: false,
            axial_stock_to_leave: 0.0,
            lead_in_radius: safe_distance,
        }
    }

    fn validate(&self) -> Result<(), FaceError> {
        let ok = self.maximum_stepover > 0.0
            && self.pass_extension >= 0.0
            && self.reduce_machining_area > 0.0
            && self.maximum_stepdown >= 0.0;
        if ok {
            Ok(())
        } else {
            Err(FaceError::InvalidParameters)
        }
    }
}

/// Why facing produced nothing.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FaceError {
    /// No contours were given (invalid job).
    NoContours,
    /// A parameter failed its validation.
    InvalidParameters,
    /// The tool does not fit inside the contours (a warning in the original).
    EmptyOffset,
    /// The end-pass extension option fails inside the kernel.
    ExtendEndPassesUnsupported,
}

/// One facing pass.
#[derive(Clone, Debug, PartialEq)]
pub struct FacePass {
    /// Start point.
    pub start: [f64; 3],
    /// End point.
    pub end: [f64; 3],
    /// Movement (cutting or finish cutting).
    pub movement: u32,
    /// Contour group.
    pub family: usize,
    /// Stepdown index.
    pub major_level: usize,
    /// Stepover index.
    pub level: usize,
}

/// Facing passes plus the warnings raised on the way.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FacePasses {
    /// The passes in generation order.
    pub passes: Vec<FacePass>,
    /// Warnings.
    pub warnings: Vec<&'static str>,
}

/// Warning for stock contours at several heights with a stock offset.
pub const WARN_LEVELS: &str = "stock contours at different heights may give unexpected results \
                               when nested; select nested stock contours on one height";

/// Groups contours by Z (sorted, stable). With an absolute depth all go in one group.
fn group_by_z(contours: &[FaceContour], eps: f64, depth_absolute: bool) -> Vec<Vec<FaceContour>> {
    let mut sorted = contours.to_vec();
    sorted.sort_by(|a, b| a.z.total_cmp(&b.z));
    if depth_absolute {
        return if sorted.is_empty() {
            Vec::new()
        } else {
            vec![sorted]
        };
    }
    let mut out = Vec::new();
    let mut cur: Vec<FaceContour> = Vec::new();
    let mut cz = 0.0;
    for c in sorted {
        if cur.is_empty() {
            cz = c.z;
        }
        if (cz - c.z).abs() < eps {
            cur.push(c);
        } else {
            if !cur.is_empty() {
                out.push(std::mem::take(&mut cur));
            }
            cz = c.z;
            cur.push(c);
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    out
}

/// An oriented box: centre, unit axis, u and v ranges.
#[derive(Clone, Copy, Debug)]
struct OBox {
    c: [f64; 2],
    a: [f64; 2],
    u: [f64; 2],
    v: [f64; 2],
}

impl OBox {
    fn local(&self, p: [f64; 2]) -> (f64, f64) {
        let (dx, dy) = (p[0] - self.c[0], p[1] - self.c[1]);
        (
            dy * self.a[1] + dx * self.a[0],
            (self.c[0] - p[0]) * self.a[1] + dy * self.a[0],
        )
    }

    fn contains(&self, p: [f64; 2]) -> bool {
        let (u, v) = self.local(p);
        self.u[0] <= u && u <= self.u[1] && self.v[0] <= v && v <= self.v[1]
    }

    fn dist2(&self, p: [f64; 2]) -> f64 {
        let (u, v) = self.local(p);
        let (mut inside, mut cu) = (0, u);
        let mut uin = 1;
        if u <= self.u[1] {
            if self.u[0] <= u {
                inside = 1;
                uin = 2;
            } else {
                cu = self.u[0];
            }
        } else {
            cu = self.u[1];
        }
        let mut cv = self.v[1];
        if v <= self.v[1] {
            if self.v[0] <= v {
                cv = v;
                inside = uin;
            } else {
                cv = self.v[0];
            }
        }
        if inside < 2 {
            let dx = (p[0] - self.c[0]) - (self.a[0] * cu - self.a[1] * cv);
            let dy = (p[1] - self.c[1]) - (self.a[0] * cv + self.a[1] * cu);
            dy * dy + dx * dx
        } else {
            0.0
        }
    }

    fn corners(&self) -> [[f64; 2]; 4] {
        let at = |u: f64, v: f64| {
            [
                self.c[0] + self.a[0] * u - self.a[1] * v,
                self.c[1] + self.a[1] * u + self.a[0] * v,
            ]
        };
        [
            at(self.u[0], self.v[0]),
            at(self.u[1], self.v[0]),
            at(self.u[1], self.v[1]),
            at(self.u[0], self.v[1]),
        ]
    }
}

fn segments_cross(p: [f64; 2], q: [f64; 2], r: [f64; 2], s: [f64; 2]) -> bool {
    let (d1x, d1y) = (q[0] - p[0], q[1] - p[1]);
    let (d2x, d2y) = (s[0] - r[0], s[1] - r[1]);
    let den = d2y * d1x - d2x * d1y;
    if den == 0.0 {
        return false;
    }
    let c1 = q[1] * p[0] - q[0] * p[1];
    let c2 = r[0] * s[1] - r[1] * s[0];
    let x = (d1x * c2 - d2x * c1) / den;
    let y = (d1y * c2 - d2y * c1) / den;
    let t1 = (x - p[0]) * d1x + (y - p[1]) * d1y;
    let t2 = (x - r[0]) * d2x + (y - r[1]) * d2y;
    0.0 <= t1 && t1 <= d1x * d1x + d1y * d1y && 0.0 <= t2 && t2 <= d2x * d2x + d2y * d2y
}

/// True when the boxes overlap or come within `d`.
fn boxes_near(a: &OBox, b: &OBox, d: f64) -> bool {
    if b.contains(a.c) || a.contains(b.c) {
        return true;
    }
    let d2 = d * d;
    let ca = a.corners();
    if ca.iter().any(|&p| b.dist2(p) <= d2) {
        return true;
    }
    let cb = b.corners();
    if cb.iter().any(|&p| a.dist2(p) <= d2) {
        return true;
    }
    (0..4).any(|i| {
        let (p, q) = (ca[i], ca[(i + 1) % 4]);
        (0..4).any(|j| segments_cross(p, q, cb[j], cb[(j + 1) % 4]))
    })
}

fn point_in_polygon(poly: &[[f64; 2]], p: [f64; 2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if p[0] < x {
                inside = !inside;
            }
        }
    }
    inside
}

/// Groups facing contours of one height by proximity in the drive frame.
struct Grouper {
    dir: [f64; 2],
    parallel: f64,
    perpendicular: f64,
}

impl Grouper {
    fn new(drive_angle: f64, parallel: f64, perpendicular: f64) -> Self {
        Grouper {
            dir: [drive_angle.cos(), drive_angle.sin()],
            parallel,
            perpendicular,
        }
    }

    /// True when a vertex box of `a` comes within `d` of a segment of `b`.
    fn near(&self, a: &[[f64; 2]], b: &[[f64; 2]], d: f64) -> bool {
        let l = self.dir[0].hypot(self.dir[1]);
        let axis = [self.dir[0] / l, self.dir[1] / l];
        for &p in a.iter().take(a.len().saturating_sub(1)) {
            let pa = OBox {
                c: p,
                a: axis,
                u: [-self.parallel, self.parallel],
                v: [-self.perpendicular, self.perpendicular],
            };
            for w in b.windows(2) {
                let (s, e) = (w[0], w[1]);
                let len = (s[0] - e[0]).hypot(s[1] - e[1]);
                let dl = (e[0] - s[0]).hypot(e[1] - s[1]);
                let pb = OBox {
                    c: [(s[0] + e[0]) * 0.5, (s[1] + e[1]) * 0.5],
                    a: [(e[0] - s[0]) / dl, (e[1] - s[1]) / dl],
                    u: [len * -0.5, len * 0.5],
                    v: [-0.0, 0.0],
                };
                if boxes_near(&pa, &pb, d) {
                    return true;
                }
            }
        }
        false
    }

    fn group(&self, contours: Vec<FaceContour>, d: f64) -> Vec<Vec<FaceContour>> {
        let mut pool: Vec<(FaceContour, Vec<[f64; 2]>)> = contours
            .into_iter()
            .map(|c| {
                let p = c.closed_points();
                (c, p)
            })
            .collect();
        let mut groups = Vec::new();
        while !pool.is_empty() {
            let mut group = vec![pool.remove(0)];
            let mut k = 0;
            while k < group.len() {
                let mut j = 0;
                while j < pool.len() {
                    let (a, b) = (&group[k].1, &pool[j].1);
                    let join = self.near(b, a, d)
                        || self.near(a, b, d)
                        || point_in_polygon(b, a[0])
                        || point_in_polygon(a, b[0]);
                    if join {
                        group.push(pool.remove(j));
                    } else {
                        j += 1;
                    }
                }
                k += 1;
            }
            groups.push(group.into_iter().map(|(c, _)| c).collect());
        }
        groups
    }
}

/// A pass before it is tagged: start, end and movement.
type RawPass = ([f64; 3], [f64; 3], u32);

struct Face<'a> {
    p: &'a FaceParams,
}

impl Face<'_> {
    fn stepover_data(&self, distance: f64) -> (usize, f64) {
        let mut steps = distance / self.p.maximum_stepover;
        if steps - steps.floor() > 1e-6 * self.p.maximum_stepover {
            steps = steps.ceil();
        }
        let n = (steps as i64).max(1) as usize;
        (n, distance / n as f64)
    }

    fn trimmed(
        &self,
        b: &BoundarySlicer,
        z: f64,
        u: f64,
        offset: f64,
    ) -> Vec<([f64; 3], [f64; 3])> {
        let mut set: SliceSet = if offset > 0.0 {
            b.slice_boundaries_with_offset(u, offset, true)
        } else {
            b.slice_boundaries(u, true)
        };
        set.join(self.p.tolerance * 10.0);
        (0..set.size())
            .map(|i| {
                let (s, e) = set.slice(i);
                ([s[0], s[1], z], [e[0], e[1], z])
            })
            .collect()
    }

    #[allow(clippy::too_many_arguments)]
    fn stepover_passes(
        &self,
        b: &BoundarySlicer,
        other_side: bool,
        z: f64,
        final_step: bool,
        last_cut_overlap: f64,
        offset: f64,
    ) -> Vec<(RawPass, usize)> {
        let p = self.p;
        let (umin, umax, n, step);
        if b.maximum() - b.minimum() <= p.maximum_stepover {
            let mid = (b.maximum() + b.minimum()) / 2.0;
            umin = mid;
            umax = mid;
            n = 1;
            step = 0.0;
        } else {
            let last_cut = p.cutter_radius - p.corner_radius - last_cut_overlap;
            let lo = b.minimum() + p.reduce_machining_area;
            let hi = b.maximum() - p.reduce_machining_area;
            if other_side {
                let flat = if p.link_spiral_ordering {
                    0.5 * (lo + hi) + last_cut
                } else {
                    lo + last_cut
                };
                let top = hi + p.cutter_radius;
                (n, step) = self.stepover_data(top - flat);
                umin = lo;
                umax = top - step;
            } else {
                let flat = if p.link_spiral_ordering {
                    0.5 * (lo + hi) - last_cut
                } else {
                    hi - last_cut
                };
                let bottom = lo - p.cutter_radius;
                (n, step) = self.stepover_data(flat - bottom);
                umin = bottom + step;
                umax = hi;
            }
        }
        let mut out = Vec::new();
        for ui in 0..n {
            let u = if other_side {
                umax - ui as f64 * step
            } else {
                umin + ui as f64 * step
            };
            for (mut s, mut e) in self.trimmed(b, z, u, offset) {
                if other_side {
                    std::mem::swap(&mut s, &mut e);
                }
                let m = if final_step {
                    movement::FINISH_CUTTING
                } else {
                    movement::CUTTING
                };
                out.push(((s, e, m), ui));
            }
        }
        out
    }

    fn face_passes(
        &self,
        contours: &[FaceContour],
        b: &BoundarySlicer,
        family: usize,
        out: &mut Vec<FacePass>,
    ) -> Result<(), FaceError> {
        let p = self.p;
        let Some(first) = contours.first() else {
            return Ok(());
        };
        let z0 = first.z;
        let mut z_high = p.stock_height;
        if !p.stock_height_absolute {
            z_high += z0;
        }
        let mut z_low = p.depth;
        if !p.depth_absolute {
            z_low += z0;
        }
        let mut steps: i64 = 1;
        if p.finishing_stepdown > 0.0 {
            z_low += p.finishing_stepdown;
            if z_low > z_high {
                steps = 0;
            }
        }
        if z_high > z_low && p.maximum_stepdown > 0.0 {
            steps = ((((z_high - z_low - p.axial_stock_to_leave) / p.maximum_stepdown).ceil())
                as i64)
                .max(1);
        }
        let stepdown = if p.even_z_steps && steps > 0 {
            (z_high - z_low - p.axial_stock_to_leave) / steps as f64
        } else {
            p.maximum_stepdown
        };
        if p.extend_end_passes {
            return Err(FaceError::ExtendEndPassesUnsupported);
        }
        let steps2 = if p.finishing_stepdown >= 0.0 {
            steps + 1
        } else {
            steps
        };
        let mut other = p.from_other_side;
        let flat = p.cutter_radius - p.corner_radius;
        let overlap = (0.02 * p.maximum_stepover).max(0.05 * flat);
        for zi in 0..steps2.max(0) {
            let mut z = (steps - 1 - zi) as f64 * stepdown + z_low + p.axial_stock_to_leave;
            if zi == steps2 - 1 && p.finishing_stepdown >= 0.0 {
                z = z_low - p.finishing_stepdown + p.axial_stock_to_leave;
            }
            let final_step = zi == steps2 - 1;
            let offset = p.cutter_radius;
            let lco = if p.link_spiral_ordering { 0.0 } else { overlap };
            let mut passes = self.stepover_passes(b, other, z, final_step, lco, offset);
            if p.link_spiral_ordering {
                let mut back = self.stepover_passes(b, !other, z, final_step, overlap, offset);
                back.reverse();
                let last = passes.len() as i64 - 1;
                let count = back.len() as i64;
                for ((s, e, m), ui) in back {
                    let level = count - ui as i64 + last;
                    passes.push(((e, s, m), level.max(0) as usize));
                }
            }
            for ((s, e, m), level) in passes {
                out.push(FacePass {
                    start: s,
                    end: e,
                    movement: m,
                    family,
                    major_level: zi as usize,
                    level,
                });
            }
            if p.both_sides {
                other = !other;
            }
        }
        Ok(())
    }
}

/// Generates the facing passes (unlinked) for the stock contours.
pub fn generate_passes(contours: &[FaceContour], p: &FaceParams) -> Result<FacePasses, FaceError> {
    if contours.is_empty() {
        return Err(FaceError::NoContours);
    }
    p.validate()?;
    let mut result = FacePasses::default();
    let z_eps = p.tolerance / 100.0;
    let mut prepared: Vec<FaceContour> = contours.to_vec();
    if p.stock_offset != 0.0 {
        let levels = group_by_z(&prepared, z_eps, p.depth_absolute);
        if levels.len() > 1 {
            result.warnings.push(WARN_LEVELS);
        }
        let mut offset = Vec::new();
        for level in levels {
            for c in level {
                if let Some(pts) = offset_polygon(&c.points, p.stock_offset) {
                    offset.push(FaceContour {
                        z: c.z,
                        points: pts,
                    });
                }
            }
        }
        prepared = offset;
        if prepared.is_empty() {
            return Err(FaceError::EmptyOffset);
        }
    }
    let spiral = p.link_spiral_ordering;
    let safe_offset = p.cutter_radius * 0.1;
    let max_distance = if spiral {
        0.0
    } else {
        2.0 * (p.cutter_radius + safe_offset) + p.lead_in_radius
    };
    let grouper = Grouper::new(
        p.drive_angle,
        2.0 * p.pass_extension,
        2.0 * p.cutter_radius - p.maximum_stepover,
    );
    let mut groups = Vec::new();
    for level in group_by_z(&prepared, z_eps, p.depth_absolute) {
        groups.extend(grouper.group(level, max_distance));
    }
    if !prepared
        .iter()
        .any(|c| offset_polygon(&c.points, -p.cutter_radius).is_some())
    {
        return Err(FaceError::EmptyOffset);
    }
    let box_width = p.tolerance * 250.0;
    // The per-group slicers keep drive angle 0 under the automatic direction: only the
    // linking boundaries take the probed angle.
    let drive = if p.automatic_direction {
        0.0
    } else {
        p.drive_angle
    };
    let face = Face { p };
    for (family, g) in groups.iter().enumerate() {
        let mut slicer = BoundarySlicer::new(drive, p.pass_extension);
        slicer.set_tolerance(p.tolerance * 0.5);
        for c in g {
            slicer.add_boundary(&c.closed_points(), true);
        }
        slicer
            .process(box_width)
            .map_err(|_| FaceError::InvalidParameters)?;
        face.face_passes(g, &slicer, family, &mut result.passes)?;
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> FaceContour {
        FaceContour {
            z,
            points: vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]],
        }
    }

    #[test]
    fn single_level_rectangle_passes() {
        // 100 x 40 mm stock, 10 mm radius cutter, default stepover 5 mm.
        let p = FaceParams::kernel_defaults(10.0, 0.01);
        let r = generate_passes(&[rect(0.0, 0.0, 100.0, 40.0, 0.0)], &p).unwrap();
        // Flat edge 39.95 - (10 - max(0.1, 0.5)) = 30.45; from 0.05 - 10: 40.4 / 5 -> 9 passes.
        let ys: Vec<f64> = r.passes.iter().map(|q| q.start[1]).collect();
        assert_eq!(ys.len(), 9);
        let step = 40.4 / 9.0;
        assert!((ys[0] - (-9.95 + step)).abs() < 1e-9);
        assert!((ys[8] - (-9.95 + 9.0 * step)).abs() < 1e-9);
        // Each pass spans the stock in X (the band reaches the whole width), run from +X.
        assert!((r.passes[0].start[0] - 100.0).abs() < 1e-9);
        assert!(r.passes[0].end[0].abs() < 1e-9);
        // One level only: the final step is finish cutting.
        assert!(
            r.passes
                .iter()
                .all(|q| q.movement == movement::FINISH_CUTTING)
        );
    }

    #[test]
    fn stepdowns_from_stock_height() {
        let mut p = FaceParams::kernel_defaults(10.0, 0.01);
        p.stock_height = 2.5;
        let r = generate_passes(&[rect(0.0, 0.0, 100.0, 40.0, 0.0)], &p).unwrap();
        let mut zs: Vec<f64> = r.passes.iter().map(|q| q.start[2]).collect();
        zs.dedup();
        assert_eq!(zs, vec![2.0, 1.0, 0.0]);
        assert_eq!(r.passes[0].movement, movement::CUTTING);
    }

    #[test]
    fn other_side_reverses_order_and_direction() {
        let mut p = FaceParams::kernel_defaults(10.0, 0.01);
        p.from_other_side = true;
        let r = generate_passes(&[rect(0.0, 0.0, 100.0, 40.0, 0.0)], &p).unwrap();
        assert!(r.passes[0].start[1] > r.passes[1].start[1]);
        assert!(r.passes[0].start[0].abs() < 1e-9);
    }

    #[test]
    fn far_contours_form_two_groups() {
        let p = FaceParams::kernel_defaults(5.0, 0.01);
        let r = generate_passes(
            &[
                rect(0.0, 0.0, 20.0, 20.0, 0.0),
                rect(200.0, 0.0, 220.0, 20.0, 0.0),
            ],
            &p,
        )
        .unwrap();
        assert!(r.passes.iter().any(|q| q.family == 1));
    }

    #[test]
    fn errors() {
        let p = FaceParams::kernel_defaults(10.0, 0.01);
        assert_eq!(generate_passes(&[], &p), Err(FaceError::NoContours));
        assert_eq!(
            generate_passes(&[rect(0.0, 0.0, 5.0, 5.0, 0.0)], &p),
            Err(FaceError::EmptyOffset)
        );
    }
}
