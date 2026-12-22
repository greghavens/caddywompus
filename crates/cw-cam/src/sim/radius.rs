//! Cutter radius compensation of the simulation stream.
//!
//! Every motion inside a section of type 0 goes through a compensation engine; other sections
//! bypass it. Points are moved into the compensation frame (the `UserTableAttach` frame placed on
//! `PartReference`, then expressed in `TPCS`) and the engine works in that frame's XY plane; what
//! it emits is mapped back by the exact inverse. A frame that changes while moves are held
//! rebuilds both transforms at once, so the held moves come back through the new inverse.
//!
//! The side comes from bits 7 and 8 of each motion's flags (0x80 left, 0x100 right, anything
//! else off). A side change flushes first; switching on, or changing side, recomputes the radius:
//! the nose radius in a turning context (type 1), half the alternative width in context type 3,
//! else half the tool diameter; 0 below 1e-9, converted from the tool's unit into the context's,
//! clamped at 0. A tool record recomputes the radius from the tool held so far and only then
//! keeps the new tool. A section works in the plane of the context in force when it starts: XY,
//! or Z/X (Y as height) for turning, where the turning origin shift (the turning origin, less
//! the nose centre unless the origin is the tip centre) is added to every compensated move.
//!
//! Compensated lines and rapids are offset by the radius to the left or right of travel. After
//! a flush the first move runs from the uncompensated point to its offset end (a lead-in); the
//! next move pulls the lead-in's end to its own offset start. A join whose directions differ
//! (dot ≤ 0 or |cross| > 1°) gets a corner arc of the radius about the programmed corner; arcs on
//! the inside of a corner are placeholders that are never written. Before each held move is
//! written, a trimming pass cuts the oldest move against later ones so inside corners and small
//! loops end at their intersection. Up to 100 moves are held. Commands and every other record
//! pass downstream at once and can overtake held moves.

use super::chain::{Event, Stage};
use super::{Helix, MotionSettings, Record, SectionType};
use crate::machine::solver::Rigid;

/// Left side flag bit.
pub const FLAG_LEFT: u32 = 0x80;
/// Right side flag bit.
pub const FLAG_RIGHT: u32 = 0x100;
/// Both side bits.
pub const FLAG_SIDE_MASK: u32 = 0x180;
/// Moves held at most.
pub const LOOK_AHEAD: usize = 100;
/// Sweep above which a helical move is a full circle.
pub const FULL_CIRCLE_SWEEP: f64 = 6.220353454107791;
/// Turn (as a cross product) above which a corner arc is inserted.
const CORNER_CROSS: f64 = 0.017453292519943295;
/// Turn (as a cross product) that a trim needs.
const TRIM_CROSS: f64 = 0.01745;

/// The NC context of the coming section, as the post sends it (`NCContext`); the default is
/// milling in millimetres.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SimContext {
    /// Context type: 0 milling (default), 1 turning; types 2 and 3 are passed on as given.
    pub kind: i32,
    /// True for inch units (unit 0), false for millimetres (unit 1, the default).
    pub inches: bool,
}

/// A tool as the post (or the read-side tool insertion) sends it (`NCTool`). Lengths are in the
/// tool's unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimTool {
    /// Tool number.
    pub number: i32,
    /// Tool type.
    pub tool_type: crate::tool::ToolType,
    /// True when the tool is in inches.
    pub inches: bool,
    /// Cutter diameter.
    pub diameter: f64,
    /// Turning nose radius.
    pub nose_radius: f64,
    /// The alternative width (its half is the radius in context type 3).
    pub alternative_width: f64,
    /// Thread pitch.
    pub thread_pitch: f64,
    /// Live (driven) tool.
    pub live: bool,
    /// Turning origin (X, Z).
    pub turning_origin: [f64; 2],
    /// Turning nose centre (X, Z).
    pub nose_center: [f64; 2],
    /// True when the tool origin is the tip centre.
    pub origin_at_tip_center: bool,
}

impl Default for SimTool {
    fn default() -> Self {
        SimTool {
            number: 0,
            tool_type: crate::tool::ToolType::Unspecified,
            inches: false,
            diameter: 0.0,
            nose_radius: 0.0,
            alternative_width: 0.0,
            thread_pitch: 0.0,
            live: true,
            turning_origin: [0.0; 2],
            nose_center: [0.0; 2],
            origin_at_tip_center: false,
        }
    }
}

/// Factor taking a tool length into the context's unit.
#[must_use]
pub fn unit_factor(tool_inches: bool, context_inches: bool) -> f64 {
    match (tool_inches, context_inches) {
        (true, false) => 25.4,
        (false, true) => 1.0 / 25.4,
        _ => 1.0,
    }
}

/// Compensation side.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// Off.
    Off,
    /// Left of travel.
    Left,
    /// Right of travel.
    Right,
}

impl Side {
    /// The side requested by a motion's flags.
    #[must_use]
    pub fn of_flags(flags: u32) -> Side {
        match flags & FLAG_SIDE_MASK {
            FLAG_LEFT => Side::Left,
            FLAG_RIGHT => Side::Right,
            _ => Side::Off,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Line,
    Rapid,
    Arc {
        center: [f64; 3],
        ccw: bool,
        full: bool,
    },
}

#[derive(Clone, Debug)]
struct Ent {
    kind: Kind,
    start: [f64; 3],
    end: [f64; 3],
    flags: u32,
    feed: f64,
    removed: bool,
    /// Programmed in-plane length at push time (0 for corner arcs).
    len: f64,
    /// Line counter of the motion (0 for corner arcs).
    line: u64,
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}
fn cross2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn plane(a: [f64; 3]) -> [f64; 2] {
    [a[0], a[1]]
}
fn len2(a: [f64; 2]) -> f64 {
    (a[0] * a[0] + a[1] * a[1]).sqrt()
}
fn unit2(a: [f64; 2]) -> [f64; 2] {
    let l = len2(a);
    [a[0] / l, a[1] / l]
}

impl Ent {
    fn center(&self) -> Option<([f64; 3], bool, bool)> {
        match self.kind {
            Kind::Arc { center, ccw, full } => Some((center, ccw, full)),
            _ => None,
        }
    }

    /// In-plane sweep of an arc in its direction, 2π for a full circle.
    fn sweep(&self) -> f64 {
        let Some((c, ccw, full)) = self.center() else {
            return 0.0;
        };
        if full {
            return std::f64::consts::TAU;
        }
        angle_between(plane(sub(self.start, c)), plane(sub(self.end, c)), ccw)
    }

    /// In-plane length of the current geometry.
    fn geometry_len(&self) -> f64 {
        match self.kind {
            Kind::Arc { center, .. } => len2(plane(sub(self.end, center))) * self.sweep(),
            _ => len2(plane(sub(self.end, self.start))),
        }
    }

    /// Unit in-plane tangent at a point of the entity.
    fn tangent_at(&self, p: [f64; 3]) -> [f64; 2] {
        match self.kind {
            Kind::Arc { center, ccw, .. } => arc_tangent(center, p, ccw),
            _ => unit2(plane(sub(self.end, self.start))),
        }
    }
}

/// Angle from `a` to `b` turning counter-clockwise (or clockwise), in [0, 2π).
fn angle_between(a: [f64; 2], b: [f64; 2], ccw: bool) -> f64 {
    let mut t = cross2(a, b).atan2(a[0] * b[0] + a[1] * b[1]);
    if !ccw {
        t = -t;
    }
    if t < 0.0 {
        t += std::f64::consts::TAU;
    }
    t
}

fn arc_tangent(center: [f64; 3], p: [f64; 3], ccw: bool) -> [f64; 2] {
    let r = plane(sub(p, center));
    if ccw {
        unit2([-r[1], r[0]])
    } else {
        unit2([r[1], -r[0]])
    }
}

/// The line-line intersection with its error estimate: (hit, ex, ey).
fn line_line(p: [f64; 2], d: [f64; 2], q: [f64; 2], e: [f64; 2]) -> Option<([f64; 2], f64, f64)> {
    const EPS: f64 = 1e-6;
    let det = d[0] * e[1] - d[1] * e[0];
    // The original sums the x component of the second direction twice.
    if det.abs() < 1e-9 || det.abs() < (d[1].abs() + d[0].abs() + e[0].abs() + e[0].abs()) * EPS {
        return None;
    }
    let a = p[0] * (p[1] + d[1]) - p[1] * (p[0] + d[0]);
    let ea = (p[1].abs() + p[0].abs() + (p[0] + d[0]).abs() + (p[1] + d[1]).abs()) * EPS;
    let b = q[0] * (q[1] + e[1]) - q[1] * (q[0] + e[0]);
    let eb = (q[1].abs() + q[0].abs() + (q[0] + e[0]).abs() + (q[1] + e[1]).abs()) * EPS;
    let nx = d[0] * b - a * e[0];
    let ny = d[1] * b - a * e[1];
    let e_det = (d[1].abs() + d[0].abs() + 2.0 * e[0].abs()) * EPS;
    let ex = nx.abs() * e_det / (det * det)
        + (e[0].abs() * ea + a.abs() * EPS + d[0].abs() * eb + b.abs() * EPS) / det.abs();
    let ey = ny.abs() * e_det / (det * det)
        + (e[1].abs() * ea + a.abs() * EPS + d[1].abs() * eb + b.abs() * EPS) / det.abs();
    Some(([nx / det, ny / det], ex, ey))
}

/// Projection parameter of `x` on the segment `p + u·d`.
fn param(x: [f64; 2], p: [f64; 2], d: [f64; 2]) -> f64 {
    let dd = d[0] * d[0] + d[1] * d[1];
    if dd <= 1e-18 {
        0.0
    } else {
        ((x[0] - p[0]) * d[0] + (x[1] - p[1]) * d[1]) / dd
    }
}

/// Fraction of an arc at which `x` lies (by angle; a full circle always gives a value in [0, 1)).
fn arc_param(e: &Ent, x: [f64; 2]) -> f64 {
    let Some((c, ccw, _)) = e.center() else {
        return 0.0;
    };
    let sweep = e.sweep();
    let a = angle_between(plane(sub(e.start, c)), [x[0] - c[0], x[1] - c[1]], ccw);
    if sweep > 0.0 { a / sweep } else { 0.0 }
}

fn circle_line(c: [f64; 2], r: f64, p: [f64; 2], d: [f64; 2]) -> Vec<[f64; 2]> {
    let f = [p[0] - c[0], p[1] - c[1]];
    let a = d[0] * d[0] + d[1] * d[1];
    let b = 2.0 * (f[0] * d[0] + f[1] * d[1]);
    let cc = f[0] * f[0] + f[1] * f[1] - r * r;
    let disc = b * b - 4.0 * a * cc;
    if a <= 0.0 || disc <= 0.0 {
        return Vec::new();
    }
    let s = disc.sqrt();
    [(-b - s) / (2.0 * a), (-b + s) / (2.0 * a)]
        .iter()
        .map(|u| [p[0] + u * d[0], p[1] + u * d[1]])
        .collect()
}

fn circle_circle(c0: [f64; 2], r0: f64, c1: [f64; 2], r1: f64) -> Vec<[f64; 2]> {
    let d = [c1[0] - c0[0], c1[1] - c0[1]];
    let l = len2(d);
    if l <= 0.0 || l > r0 + r1 || l < (r0 - r1).abs() {
        return Vec::new();
    }
    let a = (r0 * r0 - r1 * r1 + l * l) / (2.0 * l);
    let h2 = r0 * r0 - a * a;
    if h2 <= 0.0 {
        return Vec::new();
    }
    let h = h2.sqrt();
    let m = [c0[0] + a * d[0] / l, c0[1] + a * d[1] / l];
    vec![
        [m[0] - h * d[1] / l, m[1] + h * d[0] / l],
        [m[0] + h * d[1] / l, m[1] - h * d[0] / l],
    ]
}

/// The radius compensation stage.
#[derive(Debug)]
pub struct RadiusCompensation {
    side: Side,
    radius: f64,
    tool: Option<SimTool>,
    context: SimContext,
    /// Context type of the running section (fixes the plane).
    plane_kind: i32,
    /// Turning origin shift (X, Z in the compensation frame, context unit) added to the moves
    /// a turning section compensates.
    shift: [f64; 2],
    /// Programmed current point (engine frame).
    current: [f64; 3],
    /// Compensated current point (engine frame).
    comp_current: [f64; 3],
    last_dir: [f64; 2],
    buffer: Vec<Ent>,
    in_section: bool,
    first_motion: bool,
    line: u64,
    nc_output: Vec<(u64, String)>,
    last_axis_values: Vec<f64>,
    resend: bool,
    frames: [Option<super::Frame>; 3],
    forward: Rigid,
    back: Rigid,
    last_out: [f64; 3],
}

impl Default for RadiusCompensation {
    fn default() -> Self {
        RadiusCompensation {
            side: Side::Off,
            radius: 0.0,
            tool: None,
            context: SimContext::default(),
            plane_kind: 0,
            shift: [0.0; 2],
            current: [0.0; 3],
            comp_current: [0.0; 3],
            last_dir: [1.0, 0.0],
            buffer: Vec::new(),
            in_section: false,
            first_motion: false,
            line: 0,
            nc_output: Vec::new(),
            last_axis_values: Vec::new(),
            resend: false,
            frames: [None; 3],
            forward: Rigid::IDENTITY,
            back: Rigid::IDENTITY,
            last_out: [0.0; 3],
        }
    }
}

impl RadiusCompensation {
    /// True while a side is commanded (whatever the radius).
    #[must_use]
    pub fn is_compensating(&self) -> bool {
        self.side != Side::Off
    }

    /// The current compensation radius (in the context's unit).
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Recomputes the radius (and, for turning, the origin shift) from the tool held: the nose
    /// radius in a turning context, half the alternative width in context type 3, else half the
    /// diameter; 0 below 1e-9; converted into the context's unit; clamped at 0.
    fn recompute_radius(&mut self) {
        let Some(t) = self.tool else {
            self.radius = 0.0;
            return;
        };
        let mut r = match self.context.kind {
            1 => t.nose_radius,
            3 => t.alternative_width / 2.0,
            _ => t.diameter / 2.0,
        };
        if r < 1e-9 {
            r = 0.0;
        }
        let k = unit_factor(t.inches, self.context.inches);
        self.radius = (r * k).max(0.0);
        if self.context.kind == 1 {
            let (o, c) = (t.turning_origin, t.nose_center);
            let s = if t.origin_at_tip_center {
                o
            } else {
                [o[0] - c[0], o[1] - c[1]]
            };
            self.shift = [s[0] * k, s[1] * k];
        }
    }

    /// The map from compensation-frame coordinates to the engine plane: the identity for XY,
    /// and (x, y, z) to (z, x, y) for a turning section, which works in Z/X with Y as height.
    fn plane(&self) -> Rigid {
        if self.plane_kind == 1 {
            Rigid {
                r: [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                t: [0.0; 3],
            }
        } else {
            Rigid::IDENTITY
        }
    }

    fn rebuild_transforms(&mut self) {
        let f = |i: usize| self.frames[i].map_or(Rigid::IDENTITY, |f| Rigid::from_frame(&f));
        // UserTableAttach placed on PartReference (table-attach to model), then model to TPCS,
        // then into the engine plane.
        let active = f(1).then_inner(&f(0).inverse());
        self.forward = self.plane().then_inner(&f(2).inverse().then_inner(&active));
        self.back = self.forward.inverse();
    }

    fn offset_normal(&self, dir: [f64; 2]) -> [f64; 2] {
        match self.side {
            Side::Left => [-dir[1] * self.radius, dir[0] * self.radius],
            Side::Right => [dir[1] * self.radius, -dir[0] * self.radius],
            Side::Off => [0.0, 0.0],
        }
    }

    fn release_nc_output(&mut self, upto: u64, out: &mut Vec<Event>) {
        let mut keep = Vec::new();
        for (tag, text) in std::mem::take(&mut self.nc_output) {
            if tag <= upto {
                out.push(Event::Record(Record::NcOutput(text)));
            } else {
                keep.push((tag, text));
            }
        }
        self.nc_output = keep;
    }

    /// Writes a motion record (in output coordinates) with the axis values re-sent before it.
    fn write_motion(&mut self, r: Record, line: u64, out: &mut Vec<Event>) {
        if line > 0 {
            self.release_nc_output(line, out);
        }
        if self.in_section && self.resend && !self.last_axis_values.is_empty() {
            out.push(Event::Record(Record::AxisValues(
                self.last_axis_values.clone(),
            )));
        }
        if let Some(t) = super::chain::target_of(&r) {
            self.last_out = t;
        }
        out.push(Event::Record(r));
        if self.in_section {
            self.resend = true;
        }
    }

    fn emit(&mut self, e: Ent, out: &mut Vec<Event>) {
        let flags = e.flags & !FLAG_SIDE_MASK;
        let shift = if self.plane_kind == 1 {
            self.plane()
                .apply_vector([self.shift[0], 0.0, self.shift[1]])
        } else {
            [0.0; 3]
        };
        let end = self.back.apply(add(e.end, shift));
        let rec = match e.kind {
            Kind::Line => Record::Linear {
                target: end,
                feed: e.feed,
                flags,
            },
            Kind::Rapid => Record::Rapid { target: end, flags },
            Kind::Arc { center, ccw, .. } => {
                let n = self.back.apply_vector(if ccw {
                    [0.0, 0.0, 1.0]
                } else {
                    [0.0, 0.0, -1.0]
                });
                Record::Helical {
                    helix: output_helix(self.back.apply(add(center, shift)), self.last_out, end, n),
                    end,
                    feed: e.feed,
                    flags,
                }
            }
        };
        self.write_motion(rec, e.line, out);
    }

    /// One trimming pass: the oldest live move against each later one (its neighbour excepted),
    /// within 12 radii of stored length; at most one trim.
    fn trim_pass(&mut self) {
        while self.buffer.first().is_some_and(|e| e.removed) {
            self.buffer.remove(0);
        }
        let n = self.buffer.len();
        if n < 3 {
            return;
        }
        let r = self.radius;
        let mut sum = self.buffer[0].len;
        if !self.buffer[1].removed {
            sum += self.buffer[1].len;
        }
        let mut k = 2;
        while k < self.buffer.len() {
            if self.buffer[k].removed {
                k += 1;
                continue;
            }
            let adjacent = (1..k).all(|i| self.buffer[i].removed);
            match self.test_pair(k, adjacent) {
                PairResult::Trimmed => return,
                PairResult::Skip(next) => {
                    k = next;
                    continue;
                }
                PairResult::None => {}
            }
            sum += self.buffer[k].len;
            if sum > 12.0 * r {
                break;
            }
            k += 1;
        }
    }

    fn side_ok(&self, cross: f64) -> bool {
        cross.abs() > TRIM_CROSS
            && match self.side {
                Side::Left => cross > 0.0,
                Side::Right => cross < 0.0,
                Side::Off => false,
            }
    }

    fn loop_ok(&self, k: usize, u0: f64, uk: f64, adjacent: bool) -> bool {
        if adjacent {
            return true;
        }
        let between: f64 = self.buffer[1..k]
            .iter()
            .filter(|e| !e.removed)
            .map(Ent::geometry_len)
            .sum();
        let l = self.buffer[0].geometry_len() * (1.0 - u0.abs())
            + between
            + self.buffer[k].geometry_len() * uk.abs();
        l <= 6.0 * self.radius
    }

    fn do_trim(&mut self, k: usize, hit: [f64; 2], u0: f64, uk: f64) {
        let place = |e: &Ent, u: f64| -> [f64; 3] {
            let u = u.clamp(0.0, 1.0);
            [hit[0], hit[1], e.start[2] + u * (e.end[2] - e.start[2])]
        };
        let p0 = place(&self.buffer[0], u0);
        let pk = place(&self.buffer[k], uk);
        self.buffer[0].end = p0;
        self.buffer[k].start = [p0[0], p0[1], pk[2]];
        for i in [0, k] {
            if let Kind::Arc { center, ccw, .. } = self.buffer[i].kind {
                self.buffer[i].kind = Kind::Arc {
                    center,
                    ccw,
                    full: false,
                };
            }
        }
        self.buffer.drain(1..k);
    }

    fn test_pair(&mut self, k: usize, adjacent: bool) -> PairResult {
        let e0 = self.buffer[0].clone();
        let ek = self.buffer[k].clone();
        let tol = 1e-9;
        let valid_end = |x: [f64; 2]| {
            let near = |e: &Ent| {
                len2([x[0] - e.start[0], x[1] - e.start[1]]) < 1e-3
                    || len2([x[0] - e.end[0], x[1] - e.end[1]]) < 1e-3
            };
            !(near(&e0) && near(&ek))
        };
        match (e0.center(), ek.center()) {
            (None, None) => {
                let (p, d) = (plane(e0.start), plane(sub(e0.end, e0.start)));
                let (q, e) = (plane(ek.start), plane(sub(ek.end, ek.start)));
                let Some((hit, ex, ey)) = line_line(p, d, q, e) else {
                    return PairResult::None;
                };
                let tol0 = (d[0].abs() * ex + d[1].abs() * ey).max(1e-9);
                let tolk = (e[0].abs() * ex + e[1].abs() * ey).max(1e-9);
                let (u0, uk) = (param(hit, p, d), param(hit, q, e));
                if !(-tol0..=1.0 + tol0).contains(&u0) || !(-tolk..=1.0 + tolk).contains(&uk) {
                    return PairResult::None;
                }
                // Look ahead: E0 meets the next live line earlier.
                if let Some(j) = (k + 1..self.buffer.len()).find(|&j| !self.buffer[j].removed)
                    && self.buffer[j].center().is_none()
                {
                    let ej = &self.buffer[j];
                    let (qj, ej_d) = (plane(ej.start), plane(sub(ej.end, ej.start)));
                    if let Some((hj, exj, eyj)) = line_line(p, d, qj, ej_d) {
                        let tol0j = (d[0].abs() * exj + d[1].abs() * eyj).max(1e-9);
                        let tolj = (ej_d[0].abs() * exj + ej_d[1].abs() * eyj).max(1e-9);
                        let (u0j, uj) = (param(hj, p, d), param(hj, qj, ej_d));
                        if u0j + tol0j < u0
                            && uj > -tolj
                            && uj < 1.0 + tolj
                            && u0j > -tol0j
                            && u0j < 1.0 + tol0j
                        {
                            self.buffer.drain(1..k);
                            return PairResult::Skip(2);
                        }
                    }
                }
                let c = cross2(unit2(d), unit2(e));
                if self.side_ok(c) && self.loop_ok(k, u0, uk, adjacent) {
                    self.do_trim(k, hit, u0, uk);
                    return PairResult::Trimmed;
                }
                PairResult::None
            }
            (None, Some((c, _, _))) => {
                let (p, d) = (plane(e0.start), plane(sub(e0.end, e0.start)));
                let rk = len2(plane(sub(ek.end, c)));
                let hits = circle_line(plane(c), rk, p, d);
                if hits.len() < 2 {
                    if adjacent {
                        self.buffer[0].end = ek.start;
                        return PairResult::Trimmed;
                    }
                    return PairResult::None;
                }
                let mut best: Option<([f64; 2], f64, f64)> = None;
                for h in hits {
                    let (u0, uk) = (param(h, p, d), arc_param(&ek, h));
                    if !(-tol..=1.0 + tol).contains(&u0) || !(0.0..=1.0).contains(&uk) {
                        continue;
                    }
                    if !valid_end(h) {
                        continue;
                    }
                    let t = ek.tangent_at([h[0], h[1], 0.0]);
                    if !self.side_ok(cross2(unit2(d), t)) {
                        continue;
                    }
                    if best.is_none_or(|b| u0 < b.1) {
                        best = Some((h, u0, uk));
                    }
                }
                match best {
                    Some((h, u0, uk)) if self.loop_ok(k, u0, uk, adjacent) => {
                        self.do_trim(k, h, u0, uk);
                        PairResult::Trimmed
                    }
                    _ => PairResult::None,
                }
            }
            (Some((c, _, _)), None) => {
                let (q, e) = (plane(ek.start), plane(sub(ek.end, ek.start)));
                let r0 = len2(plane(sub(e0.end, c)));
                let mut best: Option<([f64; 2], f64, f64)> = None;
                for h in circle_line(plane(c), r0, q, e) {
                    let (u0, uk) = (arc_param(&e0, h), param(h, q, e));
                    if !(0.0..=1.0).contains(&u0) || !(-tol..=1.0 + tol).contains(&uk) {
                        continue;
                    }
                    if !valid_end(h) {
                        continue;
                    }
                    let t = e0.tangent_at([h[0], h[1], 0.0]);
                    if !self.side_ok(cross2(t, unit2(e))) {
                        continue;
                    }
                    if best.is_none_or(|b| u0 < b.1) {
                        best = Some((h, u0, uk));
                    }
                }
                match best {
                    Some((h, u0, uk)) if self.loop_ok(k, u0, uk, adjacent) => {
                        self.do_trim(k, h, u0, uk);
                        PairResult::Trimmed
                    }
                    _ => PairResult::None,
                }
            }
            (Some((c0, _, _)), Some((ck, _, _))) => {
                if !adjacent {
                    return PairResult::None;
                }
                let r0 = len2(plane(sub(e0.end, c0)));
                let rk = len2(plane(sub(ek.end, ck)));
                let mut best: Option<([f64; 2], f64, f64)> = None;
                for h in circle_circle(plane(c0), r0, plane(ck), rk) {
                    let (u0, uk) = (arc_param(&e0, h), arc_param(&ek, h));
                    if !(0.0..=1.0).contains(&u0) || !(0.0..=1.0).contains(&uk) {
                        continue;
                    }
                    if !valid_end(h) {
                        continue;
                    }
                    let p3 = [h[0], h[1], 0.0];
                    if !self.side_ok(cross2(e0.tangent_at(p3), ek.tangent_at(p3))) {
                        continue;
                    }
                    if best.is_none_or(|b| u0 < b.1) {
                        best = Some((h, u0, uk));
                    }
                }
                match best {
                    Some((h, u0, uk)) => {
                        self.do_trim(k, h, u0, uk);
                        PairResult::Trimmed
                    }
                    None => PairResult::None,
                }
            }
        }
    }

    fn write_oldest(&mut self, out: &mut Vec<Event>) {
        self.trim_pass();
        while self.buffer.first().is_some_and(|e| e.removed) {
            self.buffer.remove(0);
        }
        if !self.buffer.is_empty() {
            let e = self.buffer.remove(0);
            self.emit(e, out);
        }
    }

    fn flush(&mut self, out: &mut Vec<Event>) {
        while !self.buffer.is_empty() {
            self.write_oldest(out);
        }
    }

    fn push(&mut self, e: Ent, out: &mut Vec<Event>) {
        if self.buffer.len() >= LOOK_AHEAD {
            self.write_oldest(out);
        }
        self.buffer.push(e);
    }

    fn corner(
        &mut self,
        corner: [f64; 3],
        d: [f64; 2],
        to: [f64; 3],
        flags: u32,
        feed: f64,
        out: &mut Vec<Event>,
    ) {
        let p = self.last_dir;
        let cross = cross2(p, d);
        let dotp = p[0] * d[0] + p[1] * d[1];
        if !(dotp <= 0.0 || cross.abs() > CORNER_CROSS) {
            return;
        }
        let concave = match self.side {
            Side::Left => cross > 0.0,
            Side::Right => cross < 0.0,
            Side::Off => false,
        } || cross.abs() < 1e-9;
        let ccw = if self.side == Side::Left {
            concave
        } else {
            !concave
        };
        let mut moved = 0;
        if let Some(prev) = self.buffer.last_mut() {
            moved = prev.flags & 0x2;
            prev.flags &= !0x2;
        }
        let e = Ent {
            kind: Kind::Arc {
                center: corner,
                ccw,
                full: false,
            },
            start: self.comp_current,
            end: to,
            flags: (flags & !0x2) | moved,
            feed,
            removed: concave,
            len: 0.0,
            line: 0,
        };
        self.push(e, out);
        self.comp_current = to;
    }

    fn push_line(
        &mut self,
        target: [f64; 3],
        rapid: bool,
        flags: u32,
        feed: f64,
        out: &mut Vec<Event>,
    ) {
        let start = self.current;
        let kind = if rapid { Kind::Rapid } else { Kind::Line };
        let feed = if rapid { 0.0 } else { feed };
        let d2 = plane(sub(target, start));
        let l2 = d2[0] * d2[0] + d2[1] * d2[1];
        let line = self.line;
        if l2 < 1e-12 {
            let e = Ent {
                kind,
                start,
                end: [self.comp_current[0], self.comp_current[1], target[2]],
                flags,
                feed,
                removed: false,
                len: 0.0,
                line,
            };
            self.push(e, out);
            self.comp_current = target;
            self.current = target;
            return;
        }
        let dir = unit2(d2);
        let n = self.offset_normal(dir);
        let off_start = [start[0] + n[0], start[1] + n[1], start[2]];
        let off_end = [target[0] + n[0], target[1] + n[1], target[2]];
        let len = l2.sqrt();
        if self.buffer.is_empty() {
            let e = Ent {
                kind,
                start,
                end: off_end,
                flags,
                feed,
                removed: false,
                len,
                line,
            };
            self.push(e, out);
        } else {
            if self.buffer.len() == 1 && self.buffer[0].center().is_none() {
                let lead = &mut self.buffer[0];
                lead.end = off_start;
                self.last_dir = unit2(plane(sub(lead.end, lead.start)));
                self.comp_current = off_start;
            }
            self.corner(start, dir, off_start, flags, feed, out);
            let e = Ent {
                kind,
                start: off_start,
                end: off_end,
                flags,
                feed,
                removed: false,
                len,
                line,
            };
            self.push(e, out);
        }
        self.last_dir = dir;
        self.comp_current = off_end;
        self.current = target;
    }

    #[allow(clippy::too_many_arguments)]
    fn push_arc(
        &mut self,
        center: [f64; 3],
        end: [f64; 3],
        ccw: bool,
        switched_on: bool,
        mut flags: u32,
        feed: f64,
        out: &mut Vec<Event>,
    ) {
        let start = self.current;
        let line = self.line;
        let grow = matches!((self.side, ccw), (Side::Left, false) | (Side::Right, true));
        let r = self.radius;
        let rs = if grow { r } else { -r };
        let fallback = self.comp_current;
        // Each point moves along its own radial direction; a point on the centre falls back to
        // the current compensated point.
        let shift = |p: [f64; 3]| {
            let v = plane(sub(p, center));
            let l = len2(v);
            if l > 0.0 {
                [p[0] + v[0] / l * rs, p[1] + v[1] / l * rs, p[2]]
            } else {
                fallback
            }
        };
        let ra = len2(plane(sub(end, center)));
        let sweep = angle_between(plane(sub(start, center)), plane(sub(end, center)), ccw);
        let programmed_len = ra * sweep;
        let ts = arc_tangent(center, start, ccw);
        let te = arc_tangent(center, end, ccw);
        let collapse = !grow && ra <= r + 0.001;
        let mut os = shift(start);
        let mut oe = shift(end);
        let mut next_dir = te;
        if self.buffer.is_empty() && switched_on {
            // Lead-in towards the centre by the radius (3-D direction), height unchanged; the
            // last direction is left as it was.
            let dir = sub(start, center);
            let l = norm(dir);
            let p = if l > 0.0 {
                sub(start, scale(dir, r / l))
            } else {
                start
            };
            let lead_end = [p[0], p[1], start[2]];
            self.push(
                Ent {
                    kind: Kind::Line,
                    start,
                    end: lead_end,
                    flags: flags & !0x2,
                    feed,
                    removed: false,
                    len: len2(plane(sub(lead_end, start))),
                    line,
                },
                out,
            );
            self.comp_current = lead_end;
            flags &= !0x2;
            self.corner(start, ts, os, flags, feed, out);
        } else if self.buffer.is_empty() {
            // Compensation already on after a flush: the arc is offset as its chord.
            let lead_end = shift(end);
            self.push(
                Ent {
                    kind: Kind::Line,
                    start,
                    end: lead_end,
                    flags,
                    feed,
                    removed: false,
                    len: 0.0,
                    line,
                },
                out,
            );
            let chord = unit2(plane(sub(end, start)));
            let n = self.offset_normal(chord);
            os = [start[0] + n[0], start[1] + n[1], start[2]];
            oe = [end[0] + n[0], end[1] + n[1], end[2]];
            let lead = &mut self.buffer[0];
            lead.end = os;
            self.last_dir = unit2(plane(sub(lead.end, lead.start)));
            self.comp_current = os;
            self.corner(start, chord, os, flags, feed, out);
            next_dir = unit2(plane(sub(oe, os)));
        } else {
            self.corner(start, ts, os, flags, feed, out);
        }
        let e = if collapse {
            Ent {
                kind: Kind::Line,
                start: os,
                end: center,
                flags,
                feed,
                removed: false,
                len: programmed_len,
                line,
            }
        } else {
            Ent {
                kind: Kind::Arc {
                    center,
                    ccw,
                    full: false,
                },
                start: os,
                end: oe,
                flags,
                feed,
                removed: false,
                len: programmed_len,
                line,
            }
        };
        self.push(e, out);
        self.last_dir = next_dir;
        self.comp_current = if collapse { center } else { oe };
        self.current = end;
    }

    /// Sets the side requested by a motion; true when compensation was switched on by it.
    fn set_side(&mut self, side: Side, out: &mut Vec<Event>) -> bool {
        if side == self.side {
            return false;
        }
        let was_off = self.side == Side::Off;
        self.flush(out);
        self.side = side;
        if side != Side::Off {
            self.recompute_radius();
        }
        was_off && side != Side::Off
    }

    fn motion(&mut self, r: Record, out: &mut Vec<Event>) {
        self.line += 1;
        let flags = flags_of(&r);
        let side = Side::of_flags(flags);
        let compensating = side != Side::Off || self.side != Side::Off;
        let target = super::chain::target_of(&r).map(|t| self.forward.apply(t));
        if let Record::Helical {
            helix, end, feed, ..
        } = &r
        {
            let full = helix.sweep > FULL_CIRCLE_SWEEP;
            let end_t = self.forward.apply(*end);
            if self.first_motion {
                self.first_motion = false;
                if full {
                    self.current = end_t;
                    return;
                }
                self.current = end_t;
            }
            let n = self.forward.apply_vector(cross3(helix.u, helix.v));
            let in_plane = n[0].abs() < 1e-9 && n[1].abs() < 1e-9;
            if side == Side::Off {
                self.flush(out);
                self.side = Side::Off;
                self.current = end_t;
                self.comp_current = end_t;
                self.write_motion(clear_side(r), self.line, out);
                return;
            }
            let on = self.set_side(side, out);
            if !in_plane {
                self.flush(out);
                self.current = end_t;
                self.write_motion(clear_side(r), self.line, out);
                return;
            }
            let ccw = n[2] >= 0.0;
            let feed = *feed;
            if full {
                let pieces = if helix.sweep.abs() <= 6.19591884457987 {
                    1
                } else {
                    1 + (helix.sweep.abs() / 4.71238898038469) as usize
                };
                let helix = *helix;
                for i in 1..=pieces {
                    let t = i as f64 / pieces as f64;
                    let centre = add(helix.center, scale(helix.displacement, t));
                    let mut f = MotionSettings::movement_flags(2);
                    if i < pieces {
                        f |= 0x8;
                    }
                    if i == pieces {
                        f |= 0x2;
                    }
                    if i == 1 {
                        f |= 0x1;
                    }
                    self.push_arc(
                        self.forward.apply(centre),
                        self.forward.apply(helix.point(t)),
                        ccw,
                        on && i == 1,
                        f,
                        feed,
                        out,
                    );
                }
            } else {
                self.push_arc(
                    self.forward.apply(helix.center),
                    end_t,
                    ccw,
                    on,
                    flags,
                    feed,
                    out,
                );
            }
            return;
        }
        let Some(target) = target else {
            out.push(Event::Record(r));
            return;
        };
        if self.first_motion {
            self.first_motion = false;
            let c = self.current;
            if compensating && target[0] == c[0] && target[1] == c[1] && target[2] != c[2] {
                return;
            }
            self.current = target;
        }
        if side == Side::Off {
            self.flush(out);
            self.side = Side::Off;
            self.current = target;
            self.comp_current = target;
            self.write_motion(clear_side(r), self.line, out);
            return;
        }
        self.set_side(side, out);
        let (rapid, feed) = match &r {
            Record::Rapid { .. } | Record::Rapid5D { .. } => (true, 0.0),
            Record::Linear { feed, .. } | Record::Linear5D { feed, .. } => (false, *feed),
            _ => (false, 0.0),
        };
        self.push_line(target, rapid, flags, feed, out);
    }
}

enum PairResult {
    None,
    Trimmed,
    /// Entities between were dropped; continue with the entity at this index.
    Skip(usize),
}

fn flags_of(r: &Record) -> u32 {
    match r {
        Record::Linear { flags, .. }
        | Record::Linear5D { flags, .. }
        | Record::Rapid { flags, .. }
        | Record::Rapid5D { flags, .. }
        | Record::Helical { flags, .. } => *flags,
        _ => 0,
    }
}

fn clear_side(mut r: Record) -> Record {
    match &mut r {
        Record::Linear { flags, .. }
        | Record::Linear5D { flags, .. }
        | Record::Rapid { flags, .. }
        | Record::Rapid5D { flags, .. }
        | Record::Helical { flags, .. } => *flags &= !FLAG_SIDE_MASK,
        _ => {}
    }
    r
}

/// The helix of an arc from `start` about `centre` to `end` turning counter-clockwise about the
/// unit `n`: the sweep is in [0, 2π), so an arc back to its start has sweep 0.
#[must_use]
pub fn output_helix(centre: [f64; 3], start: [f64; 3], end: [f64; 3], n: [f64; 3]) -> Helix {
    let c = add(centre, scale(n, dot(n, sub(start, centre))));
    let s = sub(start, c);
    let r0 = norm(s);
    let u = if r0 > 0.0 {
        scale(s, 1.0 / r0)
    } else {
        [0.0, 0.0, 1.0]
    };
    let v = cross3(n, u);
    let d = scale(n, dot(n, sub(end, start)));
    let w = sub(sub(end, d), c);
    let mut sweep = dot(w, v).atan2(dot(w, u));
    if sweep > -1e-9 && sweep < 0.0 {
        sweep = 0.0;
    } else if sweep < 0.0 {
        sweep += std::f64::consts::TAU;
    }
    Helix {
        center: c,
        u,
        v,
        displacement: d,
        start_radius: r0,
        end_radius: norm(w),
        sweep,
    }
}

impl Stage for RadiusCompensation {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        match ev {
            Event::NcTool(t) => {
                self.recompute_radius();
                self.tool = Some(t);
                out.push(Event::NcTool(t));
            }
            Event::NcContext(c) => {
                self.context = c;
                out.push(Event::NcContext(c));
            }
            Event::Record(Record::TaggedFrame { tag, base, frame }) => {
                let slot = match (tag.as_str(), base.as_str()) {
                    ("UserTableAttach", "TableAttach") => Some(0),
                    ("PartReference", "ModelCS") => Some(1),
                    ("TPCS", "ModelCS") => Some(2),
                    _ => None,
                };
                if let Some(i) = slot {
                    self.frames[i] = Some(frame);
                    self.rebuild_transforms();
                }
                out.push(Event::Record(Record::TaggedFrame { tag, base, frame }));
            }
            Event::Record(Record::Section(t)) => {
                self.in_section = t == SectionType::Operation;
                if self.in_section {
                    self.first_motion = true;
                    self.current = [0.0; 3];
                    self.resend = true;
                    self.plane_kind = self.context.kind;
                    self.rebuild_transforms();
                }
                out.push(Event::Record(Record::Section(t)));
            }
            Event::Record(Record::SectionEnd) => {
                if self.in_section {
                    self.flush(out);
                    self.line += 1;
                    self.release_nc_output(u64::MAX, out);
                    self.resend = false;
                }
                out.push(Event::Record(Record::SectionEnd));
            }
            Event::Record(r) if !self.in_section => out.push(Event::Record(r)),
            Event::Record(Record::AxisValues(v)) => {
                let held = v.first().is_some_and(|x| x.is_nan());
                self.last_axis_values = v.clone();
                if held {
                    self.resend = true;
                } else {
                    self.resend = false;
                    out.push(Event::Record(Record::AxisValues(v)));
                }
            }
            Event::Record(Record::NcOutput(text)) => self.nc_output.push((self.line + 1, text)),
            Event::Record(r @ (Record::SimGroup(_) | Record::SimGroupEnd(_))) => {
                self.line += 1;
                out.push(Event::Record(r));
            }
            Event::Record(r) if super::chain::target_of(&r).is_some() => self.motion(r, out),
            other => out.push(other),
        }
    }

    fn finish(&mut self, _out: &mut Vec<Event>) {
        // Held moves are discarded when the stream closes.
        self.buffer.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(events: Vec<Event>) -> (RadiusCompensation, Vec<Record>) {
        let mut s = RadiusCompensation::default();
        let mut out = Vec::new();
        for e in events {
            s.process(e, &mut out);
        }
        let recs = out
            .into_iter()
            .filter_map(|e| match e {
                Event::Record(r) => Some(r),
                _ => None,
            })
            .collect();
        (s, recs)
    }

    fn section() -> Event {
        Event::Record(Record::Section(SectionType::Operation))
    }

    fn tool(d: f64, inches: bool) -> Event {
        Event::NcTool(SimTool {
            number: 1,
            diameter: d,
            inches,
            ..SimTool::default()
        })
    }

    fn lin(x: f64, y: f64, flags: u32) -> Event {
        Event::Record(Record::Linear {
            target: [x, y, 0.0],
            feed: 50.0,
            flags,
        })
    }

    fn end() -> Event {
        Event::Record(Record::SectionEnd)
    }

    fn targets(r: &[Record]) -> Vec<[f64; 3]> {
        r.iter()
            .filter_map(super::super::chain::target_of)
            .collect()
    }

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    #[test]
    fn new_tool_radius_applies_at_the_next_switch_on() {
        // The tool record recomputes from the tool held before it.
        let (s, _) = run(vec![section(), tool(2.0, false)]);
        assert_eq!(s.radius(), 0.0);
        let (s, _) = run(vec![
            section(),
            tool(0.5, true),
            lin(0.0, 0.0, 0),
            lin(5.0, 0.0, FLAG_RIGHT),
        ]);
        assert!((s.radius() - 6.35).abs() < 1e-12);
        assert!(s.is_compensating());
    }

    fn ctx(kind: i32, inches: bool) -> Event {
        Event::NcContext(SimContext { kind, inches })
    }

    fn lin3(target: [f64; 3], flags: u32) -> Event {
        Event::Record(Record::Linear {
            target,
            feed: 50.0,
            flags,
        })
    }

    #[test]
    fn radius_follows_the_context_type_and_unit() {
        let t = SimTool {
            diameter: 25.4,
            nose_radius: 0.8,
            alternative_width: 4.0,
            ..SimTool::default()
        };
        let radius = |kind, inches| {
            let (s, _) = run(vec![
                ctx(kind, inches),
                section(),
                Event::NcTool(t),
                lin(0.0, 0.0, 0),
                lin(5.0, 0.0, FLAG_LEFT),
            ]);
            s.radius()
        };
        assert_eq!(radius(0, false), 12.7);
        // A millimetre tool in an inch context.
        assert!((radius(0, true) - 0.5).abs() < 1e-12);
        assert_eq!(radius(1, false), 0.8);
        assert_eq!(radius(3, false), 2.0);
        assert_eq!(radius(2, false), 12.7);
        assert_eq!(unit_factor(true, true), 1.0);
        assert_eq!(unit_factor(true, false), 25.4);
    }

    #[test]
    fn turning_works_in_z_x_and_adds_the_origin_shift() {
        let t = SimTool {
            nose_radius: 0.8,
            turning_origin: [0.5, 0.2],
            nose_center: [0.1, 0.1],
            ..SimTool::default()
        };
        let program = |t: SimTool| {
            run(vec![
                ctx(1, false),
                section(),
                Event::NcTool(t),
                lin3([0.0; 3], 0),
                lin3([0.0, 0.0, 10.0], FLAG_LEFT),
                lin3([0.0, 0.0, 20.0], 0),
                end(),
            ])
            .1
        };
        // Along +Z with the left side, the offset is +X in the Z/X plane; the shift (origin less
        // nose centre) is added to the compensated move only.
        let t1 = targets(&program(t));
        assert!(close(t1[1], [1.2, 0.0, 10.1]), "{t1:?}");
        assert!(close(t1[2], [0.0, 0.0, 20.0]), "{t1:?}");
        // With the origin at the tip centre the shift is the turning origin itself.
        let t2 = targets(&program(SimTool {
            origin_at_tip_center: true,
            ..t
        }));
        assert!(close(t2[1], [1.3, 0.0, 10.2]), "{t2:?}");
        // A milling section keeps the XY plane, where the same move is a pure Z move that keeps
        // the current XY point and gets no shift.
        let (_, r) = run(vec![
            section(),
            Event::NcTool(t),
            lin3([0.0; 3], 0),
            lin3([0.0, 0.0, 10.0], FLAG_LEFT),
            end(),
        ]);
        assert!(close(targets(&r)[1], [0.0, 0.0, 10.0]));
    }

    #[test]
    fn convex_corner_gets_an_arc_and_the_lead_in_is_patched() {
        let (_, r) = run(vec![
            section(),
            tool(2.0, false),
            lin(0.0, 0.0, 0),
            lin(10.0, 0.0, FLAG_RIGHT),
            lin(10.0, 10.0, FLAG_RIGHT),
            lin(0.0, 10.0, FLAG_RIGHT),
            end(),
        ]);
        let t = targets(&r);
        // The lead-in is pulled to the next move's offset start (right of travel, x = 11);
        // the corner arc after it has nothing left to turn and comes out with sweep 0.
        assert!(close(t[1], [11.0, 0.0, 0.0]), "{t:?}");
        let Record::Helical { helix, .. } = &r[3] else {
            panic!("{:?}", r[3]);
        };
        assert_eq!(helix.sweep, 0.0);
        assert!(close(t[3], [11.0, 10.0, 0.0]));
        // The convex corner at (10, 10) is a quarter arc about it, counter-clockwise.
        let Record::Helical { helix, end, .. } = &r[5] else {
            panic!("{:?}", r[5]);
        };
        assert!(close(*end, [10.0, 11.0, 0.0]));
        assert!(close(helix.center, [10.0, 10.0, 0.0]));
        assert!(cross3(helix.u, helix.v)[2] > 0.0);
        assert!((helix.sweep - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert!(close(t[5], [0.0, 11.0, 0.0]));
    }

    #[test]
    fn helix_of_a_full_turn_has_zero_sweep() {
        let h = output_helix([0.0; 3], [1.0, 0.0, 0.0], [1.0, 0.0, 2.0], [0.0, 0.0, 1.0]);
        assert_eq!(h.sweep, 0.0);
        assert!(close(h.displacement, [0.0, 0.0, 2.0]));
        let h = output_helix([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]);
        assert!((h.sweep - 3.0 * std::f64::consts::FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn line_intersection_and_error_estimate() {
        let (hit, ex, ey) = line_line([0.0, 0.0], [10.0, 0.0], [5.0, -5.0], [0.0, 10.0]).unwrap();
        assert!((hit[0] - 5.0).abs() < 1e-12 && hit[1].abs() < 1e-12);
        assert!(ex > 0.0 && ey > 0.0);
        assert!(line_line([0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [2.0, 0.0]).is_none());
        assert_eq!(param([5.0, 0.0], [0.0, 0.0], [10.0, 0.0]), 0.5);
        assert_eq!(param([5.0, 0.0], [0.0, 0.0], [0.0, 0.0]), 0.0);
    }

    #[test]
    fn axis_values_are_resent_before_motions() {
        let nan = Event::Record(Record::AxisValues(vec![f64::NAN, 1.0]));
        let (_, r) = run(vec![section(), nan, lin(1.0, 0.0, 0), lin(2.0, 0.0, 0)]);
        let n = r
            .iter()
            .filter(|x| matches!(x, Record::AxisValues(_)))
            .count();
        assert_eq!(n, 2);
        let plain = Event::Record(Record::AxisValues(vec![3.0, 1.0]));
        let (_, r) = run(vec![section(), plain, lin(1.0, 0.0, 0), lin(2.0, 0.0, 0)]);
        // Forwarded at once, not before the first motion, then before the second.
        assert!(matches!(r[1], Record::AxisValues(_)));
        assert!(matches!(r[2], Record::Linear { .. }));
        assert!(matches!(r[3], Record::AxisValues(_)));
    }

    #[test]
    fn nc_output_waits_for_its_motion_and_commands_overtake() {
        let (_, r) = run(vec![
            section(),
            tool(2.0, false),
            lin(0.0, 0.0, 0),
            lin(10.0, 0.0, FLAG_LEFT),
            Event::Record(Record::NcOutput("G1".into())),
            Event::Record(Record::Command(7)),
            lin(20.0, 0.0, FLAG_LEFT),
            end(),
        ]);
        let pos = |f: &dyn Fn(&Record) -> bool| r.iter().position(f).unwrap();
        let cmd = pos(&|x| matches!(x, Record::Command(7)));
        let text = pos(&|x| matches!(x, Record::NcOutput(_)));
        assert!(cmd < text);
        // The text comes right before the move it was written for (the second compensated one).
        assert!(
            matches!(r[text + 1], Record::Linear { target, .. } if close(target, [20.0, 1.0, 0.0]))
        );
    }

    #[test]
    fn first_motion_pure_z_with_compensation_is_dropped() {
        let (_, r) = run(vec![
            section(),
            Event::Record(Record::Linear {
                target: [0.0, 0.0, 5.0],
                feed: 1.0,
                flags: FLAG_LEFT,
            }),
            end(),
        ]);
        assert!(targets(&r).is_empty());
    }

    #[test]
    fn shrinking_arc_collapses_to_its_centre() {
        // Left of a clockwise... use a counter-clockwise arc with left compensation: shrinks.
        let helix = output_helix(
            [10.0, 0.0, 0.0],
            [10.5, 0.0, 0.0],
            [10.0, 0.5, 0.0],
            [0.0, 0.0, 1.0],
        );
        let (_, r) = run(vec![
            section(),
            tool(2.0, false),
            lin(10.5, -5.0, 0),
            lin(10.5, 0.0, FLAG_LEFT),
            Event::Record(Record::Helical {
                helix,
                end: [10.0, 0.5, 0.0],
                feed: 1.0,
                flags: FLAG_LEFT,
            }),
            end(),
        ]);
        let t = targets(&r);
        assert!(close(*t.last().unwrap(), [10.0, 0.0, 0.0]), "{t:?}");
    }

    #[test]
    fn frames_move_points_into_and_out_of_the_plane() {
        let tpcs = Event::Record(Record::TaggedFrame {
            tag: "TPCS".into(),
            base: "ModelCS".into(),
            frame: super::super::Frame {
                origin: [0.0, 0.0, 0.0],
                x: [0.0, 1.0, 0.0],
                z: [0.0, 0.0, 1.0],
            },
        });
        let (s, _) = run(vec![tpcs]);
        let p = s.forward.apply([1.0, 0.0, 0.0]);
        assert!(close(p, [0.0, -1.0, 0.0]));
        assert!(close(s.back.apply(p), [1.0, 0.0, 0.0]));
    }

    #[test]
    fn rapids_stay_rapids_and_other_sections_bypass() {
        let (_, r) = run(vec![
            section(),
            tool(2.0, false),
            lin(0.0, 0.0, 0),
            Event::Record(Record::Rapid {
                target: [10.0, 0.0, 0.0],
                flags: FLAG_LEFT,
            }),
            end(),
            Event::Record(Record::Section(SectionType::BeforeOperation)),
            lin(1.0, 1.0, FLAG_LEFT),
        ]);
        assert!(
            matches!(r[2], Record::Rapid { target, flags } if close(target, [10.0, 1.0, 0.0]) && flags == 0)
        );
        assert!(matches!(r.last(), Some(Record::Linear { flags, .. }) if *flags == FLAG_LEFT));
    }
}
