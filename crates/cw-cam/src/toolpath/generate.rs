//! Simplified toolpath generators, one per strategy family.

mod hole;
mod pocket;
pub(crate) mod surface;
pub(crate) mod turning;
pub(crate) mod waterline;
use cw_math::BoundingBox3;

use super::{Cycle, Move, MoveKind, Toolpath, movement};
use crate::selection::Contour;
use crate::strategy::{Family, Strategy};

/// Everything a generator needs, in cm (lengths) and mm/min (feeds).
#[derive(Clone, Debug, PartialEq)]
pub struct GenerationInput {
    /// Strategy.
    pub strategy: Strategy,
    /// Tool diameter.
    pub tool_diameter: f64,
    /// Stepover (radial).
    pub stepover: f64,
    /// Maximum stepdown, or the axial pitch per revolution for bore and thread milling.
    pub stepdown: f64,
    /// Clearance height (absolute Z).
    pub clearance_height: f64,
    /// Retract height (absolute Z).
    pub retract_height: f64,
    /// Top of the machining (absolute Z).
    pub top_height: f64,
    /// Bottom of the machining (absolute Z).
    pub bottom_height: f64,
    /// Radial stock to leave.
    pub stock_to_leave: f64,
    /// Cutting feed.
    pub cutting_feed: f64,
    /// Plunge feed.
    pub plunge_feed: f64,
    /// Spindle speed.
    pub spindle_speed: f64,
    /// Stock box.
    pub stock: BoundingBox3,
    /// Model box (for 3D, turning and probing strategies).
    pub model: Option<BoundingBox3>,
    /// Selected contours.
    pub contours: Vec<Contour>,
    /// Peck depth for drilling (0 = none).
    pub peck: f64,
    /// Tool axis.
    pub tool_axis: [f64; 3],
}

/// Why generation failed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GenerationError {
    /// The tool diameter is not positive.
    NoTool,
    /// The strategy needs selected geometry.
    NoGeometry,
    /// A parameter is out of range.
    InvalidParameter(&'static str),
    /// Every pass of the tool falls outside the region.
    EmptyToolpath,
}

impl std::fmt::Display for GenerationError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            GenerationError::NoTool => f.write_str("no usable tool is selected"),
            GenerationError::NoGeometry => f.write_str("no machining geometry is selected"),
            GenerationError::InvalidParameter(p) => write!(f, "the parameter '{p}' is not valid"),
            GenerationError::EmptyToolpath => f.write_str("the toolpath is empty"),
        }
    }
}

struct Builder {
    tp: Toolpath,
    pos: [f64; 3],
    axis: [f64; 3],
}

impl Builder {
    fn new(start: [f64; 3], axis: [f64; 3], spindle: f64) -> Self {
        Builder {
            tp: Toolpath {
                start,
                spindle_speed: spindle,
                ..Toolpath::default()
            },
            pos: start,
            axis,
        }
    }

    fn push(&mut self, kind: MoveKind, t: [f64; 3], feed: f64, movement: u32) {
        if t == self.pos && kind != MoveKind::Rapid {
            return;
        }
        self.tp.moves.push(Move {
            kind,
            target: t,
            tool_axis: self.axis,
            feed,
            movement,
        });
        self.pos = t;
    }

    fn rapid(&mut self, t: [f64; 3]) {
        if t != self.pos {
            self.push(MoveKind::Rapid, t, 0.0, movement::RAPID);
        }
    }

    fn feed(&mut self, t: [f64; 3], feed: f64, m: u32) {
        self.push(MoveKind::Linear, t, feed, m);
    }

    /// Retract to clearance, rapid over, and drop to the retract height.
    fn reposition(&mut self, xy: [f64; 2], clearance: f64, retract: f64) {
        self.rapid([self.pos[0], self.pos[1], clearance]);
        self.rapid([xy[0], xy[1], clearance]);
        self.rapid([xy[0], xy[1], retract]);
    }
}

fn validate(i: &GenerationInput) -> Result<(), GenerationError> {
    if !i.tool_diameter.is_finite() || i.tool_diameter <= 0.0 {
        return Err(GenerationError::NoTool);
    }
    if !i.stepover.is_finite() || i.stepover <= 0.0 {
        return Err(GenerationError::InvalidParameter("stepover"));
    }
    if !i.stepdown.is_finite() || i.stepdown <= 0.0 {
        return Err(GenerationError::InvalidParameter(
            if i.strategy.name == "thread" {
                "threadPitch"
            } else {
                "maximumStepdown"
            },
        ));
    }
    if !i.top_height.is_finite() || !i.bottom_height.is_finite() || i.bottom_height > i.top_height {
        return Err(GenerationError::InvalidParameter("bottomHeight"));
    }
    if !i.retract_height.is_finite()
        || !i.clearance_height.is_finite()
        || i.retract_height < i.top_height
        || i.clearance_height < i.retract_height
    {
        return Err(GenerationError::InvalidParameter("retractHeight"));
    }
    if !i.cutting_feed.is_finite() || i.cutting_feed <= 0.0 {
        return Err(GenerationError::InvalidParameter("tool_feedCutting"));
    }
    Ok(())
}

/// Depth levels from just below `top` down to `bottom`, evenly spaced, none deeper than
/// `stepdown`.
#[must_use]
pub fn levels(top: f64, bottom: f64, stepdown: f64) -> Vec<f64> {
    let depth = top - bottom;
    if depth <= 1e-12 {
        return vec![bottom];
    }
    let n = (depth / stepdown - 1e-9).ceil().max(1.0) as usize;
    (1..=n).map(|k| top - depth * k as f64 / n as f64).collect()
}

/// Signed area of a polygon in XY (positive counter-clockwise).
#[must_use]
pub fn signed_area(p: &[[f64; 2]]) -> f64 {
    let n = p.len();
    (0..n)
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % n]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>()
        / 2.0
}

/// Offsets a closed polygon by `d` (positive outward) joining adjacent offset edges at their
/// intersection. Returns `None` when the result collapses or flips orientation.
#[must_use]
pub fn offset_polygon(p: &[[f64; 2]], d: f64) -> Option<Vec<[f64; 2]>> {
    let mut pts: Vec<[f64; 2]> = Vec::new();
    for q in p {
        if pts
            .last()
            .is_none_or(|l: &[f64; 2]| (l[0] - q[0]).hypot(l[1] - q[1]) > 1e-12)
        {
            pts.push(*q);
        }
    }
    if pts.len() > 1
        && (pts[0][0] - pts[pts.len() - 1][0]).hypot(pts[0][1] - pts[pts.len() - 1][1]) <= 1e-12
    {
        pts.pop();
    }
    let n = pts.len();
    if n < 3 {
        return None;
    }
    let area = signed_area(&pts);
    if area.abs() < 1e-18 {
        return None;
    }
    // Outward normal of a CCW polygon is to the right of each edge.
    let s = if area > 0.0 { d } else { -d };
    let lines: Vec<([f64; 2], [f64; 2])> = (0..n)
        .map(|i| {
            let (a, b) = (pts[i], pts[(i + 1) % n]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let l = dx.hypot(dy);
            let nrm = [dy / l * s, -dx / l * s];
            ([a[0] + nrm[0], a[1] + nrm[1]], [dx, dy])
        })
        .collect();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let (p1, r) = lines[(i + n - 1) % n];
        let (q1, sdir) = lines[i];
        let den = r[0] * sdir[1] - r[1] * sdir[0];
        if den.abs() < 1e-14 {
            out.push(q1);
        } else {
            let t = ((q1[0] - p1[0]) * sdir[1] - (q1[1] - p1[1]) * sdir[0]) / den;
            out.push([p1[0] + t * r[0], p1[1] + t * r[1]]);
        }
    }
    let new_area = signed_area(&out);
    if new_area * area <= 0.0 || (d < 0.0 && new_area.abs() >= area.abs()) {
        return None;
    }
    // Reject self-overlapping rings: every edge must keep its direction.
    for i in 0..n {
        let (a, b) = (out[i], out[(i + 1) % n]);
        let dir = lines[i].1;
        if (b[0] - a[0]) * dir[0] + (b[1] - a[1]) * dir[1] < -1e-12 {
            return None;
        }
    }
    Some(out)
}

fn contour_xy(c: &Contour) -> Vec<[f64; 2]> {
    c.points.iter().map(|p| [p.x, p.y]).collect()
}

fn closed_ring(b: &mut Builder, ring: &[[f64; 2]], z: f64, i: &GenerationInput, clearance: bool) {
    let first = ring[0];
    if clearance {
        b.reposition(first, i.clearance_height, i.retract_height);
    } else {
        b.feed(
            [first[0], first[1], b.pos[2]],
            i.cutting_feed,
            movement::LINK_DIRECT,
        );
    }
    b.feed(
        [first[0], first[1], z],
        i.plunge_feed.max(1e-9),
        movement::PLUNGE,
    );
    for p in ring.iter().skip(1).chain(std::iter::once(&first)) {
        b.feed([p[0], p[1], z], i.cutting_feed, movement::CUTTING);
    }
}

fn face_passes(
    i: &GenerationInput,
    extension: f64,
    corner: f64,
    tolerance: f64,
) -> Result<super::face::FacePasses, GenerationError> {
    use super::face::{FaceContour, FaceError, FaceParams, generate_passes};
    // The facing kernel works in millimetres.
    let mm = 10.0;
    let mut p = FaceParams::kernel_defaults(i.tool_diameter / 2.0 * mm, tolerance);
    p.pass_extension = extension;
    p.corner_radius = corner;
    p.maximum_stepover = i.stepover * mm;
    p.reduce_machining_area = p.maximum_stepover * 0.01;
    p.maximum_stepdown = i.stepdown * mm;
    p.stock_height = (i.top_height - i.bottom_height) * mm;
    let s = &i.stock;
    let z = i.bottom_height * mm;
    let stock = FaceContour {
        z,
        points: vec![
            [s.min.x * mm, s.min.y * mm],
            [s.max.x * mm, s.min.y * mm],
            [s.max.x * mm, s.max.y * mm],
            [s.min.x * mm, s.max.y * mm],
        ],
    };
    generate_passes(&[stock], &p).map_err(|e| match e {
        FaceError::NoContours => GenerationError::NoGeometry,
        FaceError::EmptyOffset => GenerationError::EmptyToolpath,
        FaceError::InvalidParameters | FaceError::ExtendEndPassesUnsupported => {
            GenerationError::InvalidParameter("face")
        }
    })
}

fn face(i: &GenerationInput) -> Result<Toolpath, GenerationError> {
    let passes = face_passes(i, 0., 0., 0.01)?;
    let s = &i.stock;
    let mm = 10.;
    let first = passes
        .passes
        .first()
        .map_or([s.min.x, s.min.y], |q| [q.start[0] / mm, q.start[1] / mm]);
    let mut b = Builder::new(
        [first[0], first[1], i.clearance_height],
        i.tool_axis,
        i.spindle_speed,
    );
    for q in &passes.passes {
        let st = [q.start[0] / mm, q.start[1] / mm, q.start[2] / mm];
        let en = [q.end[0] / mm, q.end[1] / mm, q.end[2] / mm];
        b.reposition([st[0], st[1]], i.clearance_height, i.retract_height);
        b.feed(st, i.plunge_feed.max(1e-9), movement::PLUNGE);
        b.feed(en, i.cutting_feed, q.movement);
    }
    b.rapid([b.pos[0], b.pos[1], i.clearance_height]);
    Ok(b.tp)
}

/// Link rectangular stock passes in alternating directions. Retain the vertical
/// circular leads for exchange even though the simulator needs linear chords.
pub(crate) fn linked_face(
    i: &GenerationInput,
    params: &crate::params::CamParameters,
) -> Result<crate::cld::Operation, GenerationError> {
    use crate::cld::{
        Motion::{Arc, Line},
        Operation, Record,
    };
    validate(i)?;
    let mm = |name| params.float(name, &[]).unwrap_or(f64::NAN) * 10.;
    let (ext, corner, tol, entry, exit) = (
        mm("passExtension"),
        mm("tool_cornerRadius"),
        mm("tolerance"),
        mm("entry_verticalRadius"),
        mm("exit_verticalRadius"),
    );
    if [ext, corner, tol, entry, exit]
        .iter()
        .any(|&v| !v.is_finite() || v < 0.)
        || tol == 0.
        || corner > i.tool_diameter * 5.
    {
        return Err(GenerationError::InvalidParameter("face"));
    }
    let data = face_passes(i, ext, corner, tol)?;
    if data.passes.is_empty() {
        return Err(GenerationError::EmptyToolpath);
    }
    let mut op = Operation::default();
    for (name, value) in [
        ("CUTTING", i.cutting_feed),
        ("LEAD_IN", i.cutting_feed),
        ("LEAD_OUT", i.cutting_feed),
        ("PLUNGE", i.plunge_feed),
        ("LINK_TRANSITION", i.cutting_feed),
    ] {
        op.records.push(Record::Feed {
            movement: name.into(),
            value,
        });
    }
    let mut motions = Vec::new();
    for level in data.passes.chunk_by(|a, b| a.major_level == b.major_level) {
        let [x, y, z] = level[0].start;
        let radius = i.tool_diameter * 5.;
        let outside = (i.stock.min.y * 10. - y).max(0.);
        let safe = ((radius * 1.1).powi(2) - outside.powi(2)).max(0.).sqrt();
        let lead = x + (safe - ext).max(0.);
        let x0 = lead + entry;
        for (h, movement) in [
            (i.clearance_height * 10., movement::RAPID),
            (i.retract_height * 10., movement::RAPID),
            (z + entry, movement::PLUNGE),
        ] {
            motions.push(Line {
                movement,
                to: [x0, y, h],
            })
        }
        if entry > 0. {
            motions.push(Arc {
                movement: movement::LEAD_IN,
                to: [lead, y, z],
                center: [lead, y, z + entry],
                normal: [0., 1., 0.],
            })
        }
        if lead > x {
            motions.push(Line {
                movement: movement::LEAD_IN,
                to: [x, y, z],
            })
        }
        let mut end = level[0].start;
        let mut sign = -1.;
        for (n, q) in level.iter().enumerate() {
            let (start, finish) = if n % 2 == 0 {
                (q.start, q.end)
            } else {
                (q.end, q.start)
            };
            if n > 0 {
                motions.push(Arc {
                    movement: movement::LINK_TRANSITION,
                    to: start,
                    center: [start[0], (start[1] + end[1]) * 0.5, z],
                    normal: [0., 0., sign],
                });
                sign = -sign;
            }
            motions.push(Line {
                movement: q.movement,
                to: finish,
            });
            end = finish;
        }
        if exit > 0. {
            let center = [end[0], end[1], z + exit];
            end = [end[0] + sign * exit, end[1], z + exit];
            motions.push(Arc {
                movement: movement::LEAD_OUT,
                to: end,
                center,
                normal: [0., -sign, 0.],
            });
        }
        motions.push(Line {
            movement: movement::RAPID,
            to: [end[0], end[1], i.clearance_height * 10.],
        });
    }
    op.push_motions(&motions, None);
    Ok(op)
}

fn contour2d(i: &GenerationInput, kerf_only: bool) -> Result<Toolpath, GenerationError> {
    if i.contours.is_empty() {
        return Err(GenerationError::NoGeometry);
    }
    let r = if kerf_only {
        i.tool_diameter / 2.0
    } else {
        i.tool_diameter / 2.0 + i.stock_to_leave
    };
    let mut b = Builder::new([0.0, 0.0, i.clearance_height], i.tool_axis, i.spindle_speed);
    let zs = if kerf_only {
        vec![i.bottom_height]
    } else {
        levels(i.top_height, i.bottom_height, i.stepdown)
    };
    for c in &i.contours {
        let pts = contour_xy(c);
        if c.closed {
            // Outer contours run counter-clockwise, bore contours clockwise.
            // A kerf follows the same material-side convention.
            let side = if signed_area(&pts) < 0. { -r } else { r };
            let ring = offset_polygon(&pts, side).ok_or(GenerationError::EmptyToolpath)?;
            for (k, z) in zs.iter().enumerate() {
                closed_ring(&mut b, &ring, *z, i, k == 0);
            }
        } else if pts.len() >= 2 {
            for z in &zs {
                b.reposition(pts[0], i.clearance_height, i.retract_height);
                b.feed(
                    [pts[0][0], pts[0][1], *z],
                    i.plunge_feed.max(1e-9),
                    movement::PLUNGE,
                );
                for p in &pts[1..] {
                    b.feed([p[0], p[1], *z], i.cutting_feed, movement::CUTTING);
                }
            }
        }
        b.rapid([b.pos[0], b.pos[1], i.clearance_height]);
    }
    if b.tp.moves.is_empty() {
        return Err(GenerationError::EmptyToolpath);
    }
    Ok(b.tp)
}

fn centroid(p: &[[f64; 2]]) -> [f64; 2] {
    let n = p.len() as f64;
    [
        p.iter().map(|q| q[0]).sum::<f64>() / n,
        p.iter().map(|q| q[1]).sum::<f64>() / n,
    ]
}

/// Drilling: one canned cycle per contour centre (deep drilling when a peck is set, else plain
/// drilling), written as a cycle record and expanded into moves the way the NC library expands
/// it. The expansion runs in millimetres, the record unit.
fn drill(i: &GenerationInput) -> Result<Toolpath, GenerationError> {
    use super::cycle;
    if i.contours.is_empty() {
        return Err(GenerationError::NoGeometry);
    }
    let mut tp = Toolpath {
        start: [0.0, 0.0, i.clearance_height],
        spindle_speed: i.spindle_speed,
        ..Toolpath::default()
    };
    let depth = i.top_height - i.bottom_height;
    let mut points = Vec::new();
    for c in &i.contours {
        let pts = contour_xy(c);
        if pts.is_empty() {
            continue;
        }
        let at = hole::circle(c).map_or_else(|| centroid(&pts), |(center, _)| center);
        tp.cycles.push(Cycle {
            position: [at[0], at[1], i.top_height],
            depth,
            peck: i.peck,
            retract: i.retract_height - i.top_height,
        });
        points.push(cycle::CyclePoint {
            position: [at[0] * 10.0, at[1] * 10.0, i.top_height * 10.0],
            axis: None,
            flags: 0,
        });
    }
    if points.is_empty() {
        return Err(GenerationError::NoGeometry);
    }
    let kind = if i.peck > 0.0 {
        cycle::kind::DEEP_DRILLING
    } else {
        cycle::kind::DRILLING
    };
    let record = cycle::Cycle::new(
        cycle::CycleParameters {
            kind,
            clearance: Some(i.clearance_height * 10.0),
            retract: Some(i.retract_height * 10.0),
            stock: Some(i.top_height * 10.0),
            depth: depth * 10.0,
            feed: i.plunge_feed.max(i.cutting_feed),
            first_peck: i.peck * 10.0,
            right_hand: true,
            back_off: -1.0,
            ..cycle::CycleParameters::default()
        },
        points,
    );
    expand_cycle(i, &mut tp, &record, "peck")?;
    Ok(tp)
}

fn expand_cycle(
    i: &GenerationInput,
    tp: &mut Toolpath,
    record: &super::cycle::Cycle,
    parameter: &'static str,
) -> Result<(), GenerationError> {
    use super::cycle::{CycleOutput, Expander};
    let mut e = Expander::new();
    let start = tp.moves.last().map_or(tp.start, |m| m.target);
    e.current = Some(start.map(|v| v * 10.0));
    e.expand(record)
        .map_err(|_| GenerationError::InvalidParameter(parameter))?;
    let cm = |p: [f64; 3]| p.map(|v| v / 10.0);
    for o in e.output {
        let (kind, target, feed, flags) = match o {
            CycleOutput::Rapid { target, flags } => (MoveKind::Rapid, target, 0.0, flags),
            CycleOutput::RapidWithAxis { target, .. } => (MoveKind::Rapid, target, 0.0, 0),
            CycleOutput::Linear {
                target,
                feed,
                flags,
            } => (MoveKind::Linear, target, feed, flags),
            CycleOutput::Arc {
                center,
                end,
                normal,
                feed,
                flags,
                clockwise,
                ..
            } => (
                MoveKind::Arc {
                    center: cm(center),
                    clockwise: clockwise ^ (normal[2] < 0.),
                },
                end,
                feed,
                flags,
            ),
            _ => continue,
        };
        tp.moves.push(Move {
            kind,
            target: cm(target),
            tool_axis: i.tool_axis,
            feed,
            movement: crate::sim::MotionSettings::movement_of(flags),
        });
    }
    Ok(())
}

fn rect(bx: &BoundingBox3) -> Vec<[f64; 2]> {
    vec![
        [bx.min.x, bx.min.y],
        [bx.max.x, bx.min.y],
        [bx.max.x, bx.max.y],
        [bx.min.x, bx.max.y],
    ]
}

/// Z-level passes: roughing clears the stock outside the model box ring by ring; finishing
/// follows the model box outline at each level.
fn z_level(i: &GenerationInput, roughing: bool) -> Result<Toolpath, GenerationError> {
    let model = i.model.ok_or(GenerationError::NoGeometry)?;
    let r = i.tool_diameter / 2.0 + i.stock_to_leave;
    let inner = offset_polygon(&rect(&model), r).ok_or(GenerationError::EmptyToolpath)?;
    let outer_limit =
        (i.stock.max.x - i.stock.min.x).max(i.stock.max.y - i.stock.min.y) + i.tool_diameter;
    let mut rings = vec![inner.clone()];
    if roughing {
        let mut d = i.stepover;
        while d < outer_limit {
            match offset_polygon(&inner, d) {
                Some(ring) => rings.push(ring),
                None => break,
            }
            d += i.stepover;
        }
        rings.reverse();
    }
    let bottom = i.bottom_height.max(model.min.z);
    let mut b = Builder::new([0.0, 0.0, i.clearance_height], i.tool_axis, i.spindle_speed);
    for z in levels(i.top_height, bottom, i.stepdown) {
        for (k, ring) in rings.iter().enumerate() {
            closed_ring(&mut b, ring, z, i, k == 0);
        }
        b.rapid([b.pos[0], b.pos[1], i.clearance_height]);
    }
    Ok(b.tp)
}

/// Turning: longitudinal passes along Z from the stock radius down to the model radius.
fn turning(i: &GenerationInput) -> Result<Toolpath, GenerationError> {
    let model = i.model.ok_or(GenerationError::NoGeometry)?;
    let stock_r = (i.stock.max.x - i.stock.min.x).max(i.stock.max.y - i.stock.min.y) / 2.0;
    let model_r =
        (model.max.x - model.min.x).max(model.max.y - model.min.y) / 2.0 + i.stock_to_leave;
    let (z_front, z_back) = (i.stock.max.z, model.min.z);
    let mut b = Builder::new(
        [
            stock_r + i.retract_height - i.top_height,
            0.0,
            z_front + 0.5,
        ],
        [0.0, 0.0, 1.0],
        i.spindle_speed,
    );
    let mut x = stock_r;
    while x > model_r + 1e-12 {
        x = (x - i.stepdown).max(model_r);
        b.rapid([x + i.stepdown, 0.0, z_front + 0.5]);
        b.rapid([x, 0.0, z_front + 0.5]);
        b.feed([x, 0.0, z_back], i.cutting_feed, movement::CUTTING);
        b.feed(
            [x + i.stepdown, 0.0, z_back],
            i.cutting_feed,
            movement::LEAD_OUT,
        );
    }
    b.rapid([stock_r + i.stepdown, 0.0, z_front + 0.5]);
    if b.tp.moves.iter().all(|m| m.kind == MoveKind::Rapid) {
        return Err(GenerationError::EmptyToolpath);
    }
    Ok(b.tp)
}

/// Probing: touches the model box from each side at mid height.
fn probe(i: &GenerationInput) -> Result<Toolpath, GenerationError> {
    let m = i.model.ok_or(GenerationError::NoGeometry)?;
    let c = m.center();
    let r = i.tool_diameter / 2.0;
    let z = (m.min.z + m.max.z) / 2.0;
    let mut b = Builder::new([c.x, c.y, i.clearance_height], i.tool_axis, 0.0);
    for (approach, touch) in [
        ([m.min.x - r - 1.0, c.y], [m.min.x - r, c.y]),
        ([m.max.x + r + 1.0, c.y], [m.max.x + r, c.y]),
        ([c.x, m.min.y - r - 1.0], [c.x, m.min.y - r]),
        ([c.x, m.max.y + r + 1.0], [c.x, m.max.y + r]),
    ] {
        b.reposition(approach, i.clearance_height, i.retract_height);
        b.feed(
            [approach[0], approach[1], z],
            i.plunge_feed.max(i.cutting_feed),
            movement::PLUNGE,
        );
        b.feed([touch[0], touch[1], z], i.cutting_feed, movement::CUTTING);
        b.feed(
            [approach[0], approach[1], z],
            i.cutting_feed,
            movement::LEAD_OUT,
        );
    }
    b.rapid([b.pos[0], b.pos[1], i.clearance_height]);
    Ok(b.tp)
}

/// Clear each floor as a separate planar region, preserving all of its
/// islands. Each region starts and ends at clearance, including the links
/// between two different depths.
pub(crate) fn recognized_pockets(
    mut input: GenerationInput,
    offset: f64,
) -> Result<Toolpath, GenerationError> {
    let mut rings = std::mem::take(&mut input.contours);
    let z = |ring: &Contour| ring.points.first().map_or(f64::NAN, |p| p.z);
    rings.sort_by(|a, b| z(a).total_cmp(&z(b)));
    let mut passes = None::<Toolpath>;
    for group in rings.chunk_by(|a, b| (z(a) - z(b)).abs() < 1e-8) {
        input.contours = group.to_vec();
        input.bottom_height = z(&group[0]) + offset;
        let path = generate(&input)?;
        if let Some(prev) = &mut passes {
            if prev.moves.last().is_some_and(|m| m.target != path.start) {
                prev.moves.push(Move {
                    kind: MoveKind::Rapid,
                    target: path.start,
                    tool_axis: input.tool_axis,
                    feed: 0.,
                    movement: movement::RAPID,
                });
            }
            prev.moves.extend(path.moves);
        } else {
            passes = Some(path);
        }
    }
    passes.ok_or(GenerationError::NoGeometry)
}

/// Generates the toolpath of a strategy.
///
/// # Errors
/// Missing tool or geometry, invalid parameters, or an empty result.
pub fn generate(i: &GenerationInput) -> Result<Toolpath, GenerationError> {
    validate(i)?;
    match i.strategy.family {
        Family::Facing => face(i),
        Family::Profile2D => contour2d(i, false),
        Family::Jet => contour2d(i, true),
        Family::Clearing2D => pocket::generate(i),
        Family::Hole if i.strategy.name == "drill" => drill(i),
        Family::Hole => hole::mill(i),
        Family::Roughing3D => z_level(i, true),
        Family::Finishing3D | Family::MultiAxis => z_level(i, false),
        Family::Turning if i.strategy.name == "turning_face" => turning::face(i),
        Family::Turning => turning(i),
        Family::Probing => probe(i),
        Family::Additive | Family::Manual | Family::Container => Ok(Toolpath::default()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Point3;

    pub(super) fn input(name: &str) -> GenerationInput {
        GenerationInput {
            strategy: Strategy::from_name(name).unwrap(),
            tool_diameter: 1.0,
            stepover: 0.4,
            stepdown: 0.5,
            clearance_height: 5.0,
            retract_height: 2.0,
            top_height: 0.0,
            bottom_height: -1.0,
            stock_to_leave: 0.0,
            cutting_feed: 1000.0,
            plunge_feed: 300.0,
            spindle_speed: 10000.0,
            stock: BoundingBox3::new(Point3::new(0.0, 0.0, -2.0), Point3::new(10.0, 5.0, 0.0)),
            model: Some(BoundingBox3::new(
                Point3::new(2.0, 1.0, -2.0),
                Point3::new(8.0, 4.0, -0.2),
            )),
            contours: vec![square(2.0, 2.0, 6.0, 4.0)],
            peck: 0.0,
            tool_axis: [0.0, 0.0, 1.0],
        }
    }

    fn square(x0: f64, y0: f64, x1: f64, y1: f64) -> Contour {
        Contour {
            points: vec![
                Point3::new(x0, y0, 0.0),
                Point3::new(x1, y0, 0.0),
                Point3::new(x1, y1, 0.0),
                Point3::new(x0, y1, 0.0),
            ],
            closed: true,
        }
    }

    fn feed_points(tp: &Toolpath) -> Vec<[f64; 3]> {
        tp.moves
            .iter()
            .filter(|m| m.kind != MoveKind::Rapid)
            .map(|m| m.target)
            .collect()
    }

    #[test]
    fn level_spacing() {
        assert_eq!(levels(0.0, -1.0, 0.5), vec![-0.5, -1.0]);
        assert_eq!(levels(0.0, -1.0, 0.4).len(), 3);
        assert_eq!(levels(0.0, 0.0, 0.4), vec![0.0]);
    }

    #[test]
    fn polygon_offsets() {
        let sq = [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]];
        let out = offset_polygon(&sq, 1.0).unwrap();
        assert_eq!(out[0], [-1.0, -1.0]);
        let inn = offset_polygon(&sq, -1.0).unwrap();
        assert!((signed_area(&inn) - 4.0).abs() < 1e-12);
        assert!(offset_polygon(&sq, -2.5).is_none());
    }

    #[test]
    fn facing_covers_the_stock() {
        let tp = generate(&input("face")).unwrap();
        let pts = feed_points(&tp);
        assert!(pts.iter().all(|p| p[2] >= -1.0 - 1e-12));
        // Passes run across the stock from +X to X 0.
        assert!(pts.iter().any(|p| (p[0] - 10.0).abs() < 1e-9));
        assert!(pts.iter().any(|p| p[0].abs() < 1e-9));
        assert_eq!(tp.moves.last().unwrap().target[2], 5.0);
    }

    #[test]
    fn contour_stays_one_radius_outside() {
        let tp = generate(&input("contour2d")).unwrap();
        let cut: Vec<_> = tp
            .moves
            .iter()
            .filter(|m| m.movement == movement::CUTTING)
            .collect();
        for m in &cut {
            let p = m.target;
            let dx = (1.5 - p[0]).max(p[0] - 6.5);
            let dy = (1.5 - p[1]).max(p[1] - 4.5);
            assert!(dx.abs() < 1e-9 || dy.abs() < 1e-9, "{p:?}");
        }
        // Two depth levels.
        let zs: std::collections::BTreeSet<i64> =
            cut.iter().map(|m| (m.target[2] * 1e6) as i64).collect();
        assert_eq!(zs.len(), 2);
        let mut none = input("contour2d");
        none.contours.clear();
        assert_eq!(generate(&none), Err(GenerationError::NoGeometry));
    }

    #[test]
    fn pocket_stays_inside() {
        let tp = generate(&input("pocket2d")).unwrap();
        for p in feed_points(&tp) {
            assert!(
                p[0] >= 2.5 - 1e-9
                    && p[0] <= 5.5 + 1e-9
                    && p[1] >= 2.5 - 1e-9
                    && p[1] <= 3.5 + 1e-9,
                "{p:?}"
            );
        }
        assert!(tp.feed_distance() > 0.0);
    }

    #[test]
    fn a_clockwise_bore_contour_offsets_into_the_opening() {
        let mut i = input("contour2d");
        i.contours[0].points.reverse();
        let t = generate(&i).unwrap();
        for [x, y, _] in feed_points(&t) {
            assert!(
                (2.5..=5.5).contains(&x) && (2.5..=3.5).contains(&y),
                "{x} {y}"
            );
        }
    }

    #[test]
    fn nested_pocket_rings_leave_islands_even_when_every_loop_has_the_same_winding() {
        use crate::stock::{CutOptions, DexelStock, ToolProfile};
        use crate::tool::{ToolGeometry, ToolType};
        let mut i = input("pocket2d");
        i.contours = vec![
            square(0., 0., 8., 8.),
            square(2., 2., 6., 6.),
            square(3., 3., 5., 5.),
        ];
        let path = generate(&i).unwrap();
        let mut stock = DexelStock::from_box([0., 0., -1.], [8., 8., 0.], 0.1);
        let cutter = ToolProfile::from_geometry(
            ToolType::FlatEndMill,
            &ToolGeometry {
                cutter_diameter: i.tool_diameter,
                flute_length: 2.,
                body_length: 2.,
                ..ToolGeometry::default()
            },
        );
        let result = stock.cut_toolpath(&cutter, &path, &CutOptions::default());
        assert!(result.contacts.is_empty());
        let material = |x, y| {
            let (u, v) = stock.cell_of(x, y);
            !stock.rays[v * stock.nx + u].is_empty()
        };
        assert!(!material(1., 4.) && !material(7., 4.));
        assert!(material(2.5, 4.) && material(5.5, 4.));
        assert!(!material(4., 4.));
        assert!(material(2.5, 2.5));
    }

    #[test]
    fn narrow_links_split_a_pocket_into_independent_regions() {
        let mut i = input("pocket2d");
        i.contours[0].points = [
            [0., 0.],
            [3., 0.],
            [3., 1.25],
            [5., 1.25],
            [5., 0.],
            [8., 0.],
            [8., 3.],
            [5., 3.],
            [5., 1.75],
            [3., 1.75],
            [3., 3.],
            [0., 3.],
        ]
        .map(|[x, y]| Point3::new(x, y, 0.))
        .to_vec();
        let tp = generate(&i).unwrap();
        let mut previous = tp.start;
        let mut cut = [false; 2];
        for m in tp.moves {
            let [x, y, z] = m.target;
            if z < 0. {
                // The tool can reach into the neck until it touches the
                // nearest corner. Its disk must clear both shoulders.
                let gap = (x - 4.).abs() - 1.;
                let side = (0.25 - (y - 1.5).abs()).max(0.);
                assert!(gap > 0. && gap.hypot(side) >= 0.5 - 1e-7, "{x}, {y}");
                cut[usize::from(x >= 5.)] = true;
            }
            if (x - 4.) * (previous[0] - 4.) <= 0. {
                assert!(z >= i.clearance_height && previous[2] >= i.clearance_height);
            }
            previous = m.target;
        }
        assert_eq!(cut, [true, true]);
    }

    fn wall(cx: f64, cy: f64, r: f64) -> Contour {
        let mut points: Vec<_> = [0., 0.2, 0.3, 0.8, 1.6, 2.3, 3.4, 4.6, 5.6]
            .into_iter()
            .map(|a: f64| Point3::new(cx + r * a.cos(), cy + r * a.sin(), 0.))
            .collect();
        points.push(points[0]);
        Contour {
            points,
            closed: true,
        }
    }

    #[test]
    fn bore_compensation_and_thread_pitch() {
        for name in ["bore", "thread"] {
            let mut i = input(name);
            i.contours = vec![wall(3., 2., 1.5)];
            i.stock_to_leave = 0.1;
            i.stepdown = 0.3;
            let tp = generate(&i).unwrap();
            assert!(tp.cycles.is_empty());
            let mut prev = tp.start;
            let mut turns = 0.;
            let mut finish = 0;
            for m in &tp.moves {
                if let MoveKind::Arc { center, clockwise } = m.kind {
                    let dz = m.target[2] - prev[2];
                    if dz.abs() > 1e-10 {
                        assert_eq!(name == "thread", dz > 0.);
                        assert!((center[0] - 3.).hypot(center[1] - 2.) < 1e-10);
                        assert!(!clockwise);
                        let arc = super::super::move_length(prev, m);
                        let revolutions =
                            (arc * arc - dz * dz).sqrt() / (std::f64::consts::TAU * 0.9);
                        assert!((dz.abs() / revolutions - i.stepdown).abs() < 1e-9);
                        turns += revolutions;
                    } else if prev == m.target && m.target[2] == -1. {
                        finish += 1;
                    }
                }
                prev = m.target;
            }
            assert!((turns - 1. / 0.3).abs() < 1e-9);
            assert_eq!(finish, usize::from(name == "bore"));
            assert_eq!(prev[2], i.clearance_height);
        }
    }

    #[test]
    fn circular_milling_resolves_each_wall_and_leaves_clearance() {
        let mut i = input("circular");
        i.contours = vec![wall(2., 2., 1.), wall(7., 2., 1.5)];
        i.contours[1].points.reverse();
        let tp = generate(&i).unwrap();
        assert!(tp.cycles.is_empty());
        let mut previous = tp.start;
        let mut finishes = vec![];
        for m in &tp.moves {
            if let MoveKind::Arc { center, .. } = m.kind
                && previous == m.target
            {
                finishes.push((
                    center[0],
                    m.target[2],
                    (previous[0] - center[0]).hypot(previous[1] - center[1]),
                ));
            }
            if (previous[0] - m.target[0]).abs() > 3. {
                assert_eq!(
                    (previous[2], m.target[2]),
                    (i.clearance_height, i.clearance_height)
                );
            }
            previous = m.target;
        }
        assert_eq!(finishes.len(), 4);
        for ((x, z, r), expected) in finishes.into_iter().zip([
            (2., -0.5, 0.5),
            (2., -1., 0.5),
            (7., -0.5, 1.),
            (7., -1., 1.),
        ]) {
            assert!(
                (x - expected.0).abs() + (z - expected.1).abs() + (r - expected.2).abs() < 1e-9
            );
        }
        i.strategy = Strategy::from_name("drill").unwrap();
        let drill = generate(&i).unwrap();
        assert!((drill.cycles[1].position[0] - 7.).abs() < 1e-10);
        i.strategy = Strategy::from_name("bore").unwrap();
        i.tool_diameter = 2.1;
        assert_eq!(generate(&i), Err(GenerationError::EmptyToolpath));
        i.contours[0].points[2].x += 0.1;
        assert_eq!(generate(&i), Err(GenerationError::NoGeometry));
    }

    #[test]
    fn drilling_cycles() {
        let mut i = input("drill");
        i.contours = vec![square(1.0, 1.0, 2.0, 2.0), square(5.0, 1.0, 6.0, 2.0)];
        i.peck = 0.4;
        let tp = generate(&i).unwrap();
        assert_eq!(tp.cycles.len(), 2);
        assert_eq!(tp.cycles[0].position, [1.5, 1.5, 0.0]);
        assert_eq!(tp.cycles[0].depth, 1.0);
        // Deep drilling to 1 cm in 0.4 cm pecks: three cutting feeds per hole, each followed by
        // a rapid retract, with a re-approach 0.125 mm above the previous depth.
        let cutting: Vec<f64> = tp
            .moves
            .iter()
            .filter(|m| m.movement == movement::CUTTING)
            .map(|m| m.target[2])
            .collect();
        assert_eq!(cutting.len(), 6);
        assert!((cutting[0] + 0.4).abs() < 1e-12 && (cutting[2] + 1.0).abs() < 1e-12);
        assert!(
            tp.moves
                .iter()
                .any(|m| m.kind == MoveKind::Rapid && (m.target[2] + 0.4 - 0.0125).abs() < 1e-12)
        );
        // Without a peck it is a single plunge per hole.
        i.peck = 0.0;
        let tp = generate(&i).unwrap();
        assert_eq!(
            tp.moves
                .iter()
                .filter(|m| m.movement == movement::CUTTING)
                .count(),
            2
        );
    }

    #[test]
    fn three_d_turning_and_probing() {
        let rough = generate(&input("adaptive")).unwrap();
        let finish = generate(&input("parallel")).unwrap();
        assert!(rough.feed_distance() > finish.feed_distance());
        // Roughing never goes below the model bottom or into the model box.
        for p in feed_points(&rough) {
            let inside = p[0] > 2.5 && p[0] < 7.5 && p[1] > 1.5 && p[1] < 3.5;
            assert!(!inside, "{p:?}");
        }
        let turn = generate(&input("turning_face")).unwrap();
        assert!(turn.feed_distance() > 0.0);
        let probe = generate(&input("probe")).unwrap();
        assert_eq!(
            probe
                .moves
                .iter()
                .filter(|m| m.movement == movement::CUTTING)
                .count(),
            4
        );
        assert!(generate(&input("additive_arrange")).unwrap().is_empty());
    }

    #[test]
    fn parameter_checks() {
        let mut i = input("face");
        i.tool_diameter = 0.0;
        assert_eq!(generate(&i), Err(GenerationError::NoTool));
        let mut i = input("face");
        i.bottom_height = 1.0;
        assert!(matches!(
            generate(&i),
            Err(GenerationError::InvalidParameter(_))
        ));
        let mut i = input("face");
        i.stepover = -1.0;
        assert!(generate(&i).is_err());
    }
}
