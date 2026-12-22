//! The simulation stream processing stages. The post side runs mode checks, cutter radius
//! compensation, the kinematic solver and turning threading, in that order, in front of the
//! stream writer ([`ProcessingChain`]). The read side feeds a finished stream twice: once through
//! tool insertion to the data store, and once through issue checking into the machine-motion
//! recorder ([`ReadSide`]).
//!
//! Events that never reach the text stream as such (TCP and tilted-work-plane changes, retract
//! to limit, post movements, and the context and tool data) travel as [`Event`] variants next
//! to the stream records. Issue codes: 5 when the post's axis ordering does not fit the machine,
//! 7 when the solver does not fit the ordering, 14 for a tilted work plane started while TCP is
//! active, 16 and 17 for a TCP or tilted-work-plane change while radius compensation is active,
//! 8 for a failed solve and 23 for a retract to limit without linear limits. Overtravel is not an issue: the solver stage
//! collects it separately.

use super::{
    ISSUE_RETRACT_WITHOUT_LIMITS, ISSUE_SOLVE_FAILED, Record, SectionType, severity_of_issue,
};
use crate::machine::solver::{MachineSolver, Rigid};

/// A tilted work plane started while TCP is active.
pub const ISSUE_TWP_WITH_TCP: i32 = 14;
/// TCP mode changed while radius compensation is active.
pub const ISSUE_TCP_DURING_COMPENSATION: i32 = 16;
/// Tilted-work-plane mode changed while radius compensation is active.
pub const ISSUE_TWP_DURING_COMPENSATION: i32 = 17;

/// Tilted work plane mode.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum TiltedWorkPlane {
    /// Off.
    #[default]
    Off,
    /// By Euler angles: the post's convention number (0..24) and the angles in radians.
    ByEulerAngles(i32, [f64; 3]),
    /// By spatial angles (radians).
    BySpatialAngles([f64; 3]),
    /// Aligned to the current pose.
    ByAlignToPose,
}

/// An event of the chain.
#[derive(Clone, Debug, PartialEq)]
pub enum Event {
    /// A stream record.
    Record(Record),
    /// TCP mode on/off.
    TcpMode(bool),
    /// Tilted work plane change.
    TiltedWorkPlane(TiltedWorkPlane),
    /// The NC context (`NCContext`).
    NcContext(super::radius::SimContext),
    /// The tool (`NCTool`), from the post or the read-side tool insertion.
    NcTool(super::radius::SimTool),
    /// Retract along the tool axis to the machine limit.
    RetractAlongToolAxisToLimit,
    /// A post movement to a target in work or machine coordinates.
    Movement(Movement),
}

/// One coordinate of a [`Movement`].
#[derive(Clone, Debug, PartialEq)]
pub enum MovementCoordinate {
    /// X of the target point.
    X(f64),
    /// Y of the target point.
    Y(f64),
    /// Z of the target point.
    Z(f64),
    /// A machine axis named as in the post's axis ordering.
    Named(String, f64),
}

/// A post movement to a target (`moveToTargetInWorkCoords` / `moveToTargetInMachineCoords`).
#[derive(Clone, Debug, PartialEq)]
pub struct Movement {
    /// Machine-axis coordinates (true) or work coordinates (false).
    pub machine_coords: bool,
    /// Programming mode: 0 rapid, 1 feed; any other value moves without a motion record.
    pub mode: i32,
    /// Feedrate kind and value (kind 1 carries a feed).
    pub feedrate: Option<(i32, f64)>,
    /// Teleport: the forwarded motion is disjoint.
    pub teleport: bool,
    /// Kinematic interpolation mode of the forwarded motion.
    pub interpolation: u32,
    /// Rotary traverse in the programmed direction.
    pub rotary_traverse: bool,
    /// Coordinates.
    pub coordinates: Vec<MovementCoordinate>,
}

/// A processing stage.
pub trait Stage: std::fmt::Debug {
    /// Handles one event, pushing the events for the next stage.
    fn process(&mut self, ev: Event, out: &mut Vec<Event>);
    /// Flushes buffered events at the end of the stream.
    fn finish(&mut self, _out: &mut Vec<Event>) {}
}

fn issue(code: i32, text: &str) -> Event {
    Event::Record(Record::Issue {
        code,
        text: text.to_string(),
    })
}

/// TCP and tilted-work-plane state kept by the controller-state stages: each mode is 0 while
/// unknown, 1 off, 2 on.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ControllerState {
    /// TCP mode (0 unknown, 1 off, 2 on).
    pub tcp_mode: u8,
    /// Tilted-work-plane mode (0 unknown, 1 off, 2 on).
    pub twp_mode: u8,
    /// Current tilted work plane.
    pub tilted_work_plane: TiltedWorkPlane,
}

impl ControllerState {
    /// Applies a TCP or tilted-work-plane event; an activating plane while TCP is unknown sets
    /// TCP off.
    pub fn update(&mut self, ev: &Event) {
        match ev {
            Event::TcpMode(on) => self.tcp_mode = if *on { 2 } else { 1 },
            Event::TiltedWorkPlane(t) => {
                let active = *t != TiltedWorkPlane::Off;
                if active && self.tcp_mode == 0 {
                    self.tcp_mode = 1;
                }
                self.twp_mode = if active { 2 } else { 1 };
                self.tilted_work_plane = *t;
            }
            _ => {}
        }
    }
}

/// The first stage: tracks the controller state and checks mode changes. Every event is
/// forwarded first; then an activating tilted work plane while TCP is on raises 14, and a TCP
/// change (16) or tilted-work-plane change (17) while the next stage, radius compensation, is
/// compensating raises its code. One plane event can raise both 14 and 17.
#[derive(Debug, Default)]
pub struct CatchErrors {
    /// The controller state.
    pub state: ControllerState,
    /// Whether the radius-compensation stage is compensating (kept current by the chain).
    pub compensating: bool,
}

impl Stage for CatchErrors {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        self.state.update(&ev);
        let (tcp_change, twp) = match &ev {
            Event::TcpMode(_) => (true, None),
            Event::TiltedWorkPlane(t) => (false, Some(*t)),
            _ => (false, None),
        };
        out.push(ev);
        if tcp_change && self.compensating {
            out.push(issue(
                ISSUE_TCP_DURING_COMPENSATION,
                "TCP mode cannot change while radius compensation is active",
            ));
        }
        if let Some(t) = twp {
            if t != TiltedWorkPlane::Off && self.state.tcp_mode == 2 {
                out.push(issue(
                    ISSUE_TWP_WITH_TCP,
                    "a tilted work plane cannot start while TCP is active; fix the post configuration",
                ));
            }
            if self.compensating {
                out.push(issue(
                    ISSUE_TWP_DURING_COMPENSATION,
                    "the tilted work plane cannot change while radius compensation is active",
                ));
            }
        }
    }
}

pub(crate) fn target_of(r: &Record) -> Option<[f64; 3]> {
    match r {
        Record::Linear { target, .. }
        | Record::Linear5D { target, .. }
        | Record::Rapid { target, .. }
        | Record::Rapid5D { target, .. } => Some(*target),
        Record::Helical { end, .. } => Some(*end),
        _ => None,
    }
}

/// Turning threading: while feed is synchronised with the spindle (command 12) and a turning
/// tool is active, the table spindle axis follows the Z travel at the tool's thread pitch.
///
/// A turning tool is active when a context and a tool are known and either the context is
/// turning (type 1), or it is milling (type 0) and the tool is a spinning type whose live flag
/// is off (a non-driven mill or drill on a lathe).
///
/// - Commands 4/5 set the spindle direction (5 counts positive) and, like 6, switch the spindle
///   on when a turning tool is active; 7 switches it off and ends synchronisation (turning tool
///   active only); 12 starts synchronisation; both 7 and 12 reset the accumulated angle and drop
///   held values. 13 ends synchronisation and, with the spindle on, first returns the spindle
///   axis to 0 at the last point (axis values, then a disjoint rapid of movement 17).
/// - While synchronised, axis values are held instead of forwarded, with the spindle slot set to
///   the accumulated angle: each Z change adds ±360·|dz|/pitch degrees (pitch in mm).
/// - While synchronised, a linear move sends the held values first and goes out with the
///   shortest rotary traverse; with no values held it is dropped.
#[derive(Debug, Default)]
pub struct TurningThreading {
    spindle_part: Option<String>,
    z_slot: Option<usize>,
    spindle_slot: Option<usize>,
    positive: bool,
    spindle_on: bool,
    synchronized: bool,
    last_z: f64,
    last_point: Option<[f64; 3]>,
    /// Last axis values forwarded.
    pub last_axis_values: Option<Vec<f64>>,
    context: Option<super::radius::SimContext>,
    tool: Option<super::radius::SimTool>,
    angle: f64,
    pending: Option<Vec<f64>>,
}

impl TurningThreading {
    /// A stage whose spindle axis is the machine part `spindle_part` (the table's spindle axis).
    #[must_use]
    pub fn new(spindle_part: Option<String>) -> Self {
        TurningThreading {
            spindle_part,
            ..TurningThreading::default()
        }
    }

    fn turning_active(&self) -> bool {
        match (self.context, self.tool) {
            (Some(c), Some(t)) => {
                c.kind == 1 || (c.kind == 0 && t.tool_type.is_spinning() && !t.live)
            }
            _ => false,
        }
    }

    fn teleport_spindle(&mut self, out: &mut Vec<Event>) {
        let (Some(values), Some(point), Some(slot)) = (
            self.last_axis_values.clone(),
            self.last_point,
            self.spindle_slot,
        ) else {
            return;
        };
        let mut values = values;
        if let Some(v) = values.get_mut(slot) {
            *v = 0.0;
        }
        out.push(Event::Record(Record::AxisValues(values.clone())));
        let mut flags = super::MotionSettings::default();
        flags.set_movement(17);
        flags.set_disjoint(true);
        out.push(Event::Record(Record::Rapid {
            target: point,
            flags: flags.0,
        }));
        self.last_axis_values = Some(values);
    }
}

impl Stage for TurningThreading {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        match ev {
            Event::NcContext(c) => {
                self.context = Some(c);
                out.push(ev);
            }
            Event::NcTool(t) => {
                self.tool = Some(t);
                out.push(ev);
            }
            Event::Record(Record::AxisOrdering(ref list)) => {
                self.z_slot = list.iter().position(|(n, _)| n == "Z");
                self.spindle_slot = self
                    .spindle_part
                    .as_ref()
                    .and_then(|id| list.iter().position(|(_, p)| p == id));
                out.push(ev);
            }
            Event::Record(Record::Command(c)) => {
                match c {
                    4..=6 => {
                        if c != 6 {
                            self.positive = c == 5;
                        }
                        if self.turning_active() {
                            self.spindle_on = true;
                        }
                    }
                    7 => {
                        if self.turning_active() {
                            self.spindle_on = false;
                            self.synchronized = false;
                            self.angle = 0.0;
                            self.pending = None;
                        }
                    }
                    12 => {
                        self.synchronized = true;
                        self.angle = 0.0;
                        self.pending = None;
                    }
                    13 => {
                        self.synchronized = false;
                        if self.spindle_on {
                            self.teleport_spindle(out);
                        }
                    }
                    _ => {}
                }
                out.push(ev);
            }
            Event::Record(Record::AxisValues(v)) => {
                let active = self.turning_active();
                if let (Some(z), Some(slot), true, true, Some(t)) = (
                    self.z_slot,
                    self.spindle_slot,
                    active,
                    self.synchronized,
                    self.tool,
                ) {
                    let pitch = t.thread_pitch * super::radius::unit_factor(t.inches, false);
                    let new_z = v.get(z).copied().unwrap_or(f64::NAN);
                    let dz = new_z - self.last_z;
                    if pitch > 0.0 && dz.is_finite() && dz != 0.0 {
                        let sign = if self.positive { 360.0 } else { -360.0 };
                        let a = sign * dz.abs() / pitch;
                        if a.is_finite() && a != 0.0 {
                            self.angle += a;
                        }
                    }
                    let mut held = v;
                    if let Some(x) = held.get_mut(slot) {
                        *x = self.angle;
                    }
                    self.last_z = new_z;
                    self.pending = Some(held);
                } else if active {
                    if let Some(z) = self.z_slot.and_then(|z| v.get(z)) {
                        self.last_z = *z;
                    }
                    self.last_axis_values = Some(v.clone());
                    out.push(Event::Record(Record::AxisValues(v)));
                } else {
                    out.push(Event::Record(Record::AxisValues(v)));
                }
            }
            Event::Record(Record::Linear {
                target,
                feed,
                flags,
            }) => {
                self.last_point = Some(target);
                if !self.synchronized {
                    out.push(Event::Record(Record::Linear {
                        target,
                        feed,
                        flags,
                    }));
                    return;
                }
                let mut f = super::MotionSettings(flags);
                f.set_rotary_traverse_mode(false);
                if let Some(p) = self.pending.clone() {
                    out.push(Event::Record(Record::AxisValues(p.clone())));
                    self.last_axis_values = Some(p);
                    out.push(Event::Record(Record::Linear {
                        target,
                        feed,
                        flags: f.0,
                    }));
                }
            }
            Event::Record(Record::Rapid { target, flags }) => {
                self.last_point = Some(target);
                out.push(Event::Record(Record::Rapid { target, flags }));
            }
            Event::Record(r @ Record::Rapid5D { .. }) => {
                self.last_point = target_of(&r);
                out.push(Event::Record(r));
            }
            other => out.push(other),
        }
    }
}

/// Before every section that is not a no-tool section, emits the tool of the operation named
/// by the last `OperationId` record (0 at first); an operation without a known tool gives an
/// empty tool. Nothing else is added.
#[derive(Debug, Default)]
pub struct NcToolInsertion {
    operation_id: i32,
    /// Tool of each operation id.
    pub tools: std::collections::BTreeMap<i32, super::radius::SimTool>,
}

impl Stage for NcToolInsertion {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        match &ev {
            Event::Record(Record::OperationId(id)) => self.operation_id = *id,
            Event::Record(Record::Section(t)) if *t != SectionType::NoTool => {
                let tool = self
                    .tools
                    .get(&self.operation_id)
                    .copied()
                    .unwrap_or_default();
                out.push(Event::NcTool(tool));
            }
            _ => {}
        }
        out.push(ev);
    }
}

/// The kinematic solver stage, itself a controller-state stage. The post's `AxisOrdering` is
/// applied to the machine and forwarded unchanged; the stage never writes one itself.
///
/// An `AxisValues` record with at least two values and a NaN first value asks for a solve: it
/// is held back, and the next motion (rapid, linear, 5D or helical) moves the machine to the
/// held values (refused when the count differs from the ordering), solves the linear axes for
/// the motion's end point, reports a failure with code 8, and forwards the machine's whole pose
/// as `AxisValues` before the motion. Any other `AxisValues` record moves the machine and is
/// forwarded at once. A motion with nothing held passes unchanged.
///
/// A [`Movement`] is replaced by the machine's resulting pose (`AxisValues`) and a `Rapid5D` or
/// `Linear5D` whose tool axis is the head's z axis in table coordinates; nothing is forwarded
/// while the ordering is empty, and a failed solve on this path is not reported.
///
/// Tagged frames place the post's coordinates: a post point goes through the tilted plane
/// (mode 2) or the post output frame (mode 1) into `WorkCS`, through `WorkCS` into the model,
/// into `PartReference` coordinates, and through `UserTableAttach` into table coordinates. Mode
/// 2 is used while a tilted plane is on, else mode 1 while TCP is on, else mode 3 (neither).
///
/// A retract to the limit on a machine whose solved axes have no limits is reported with code
/// 23. The overtravel of every pending-path pose is collected separately.
#[derive(Debug)]
pub struct SolverStage {
    solver: MachineSolver,
    pending: Option<Vec<f64>>,
    /// Controller state.
    pub state: ControllerState,
    frames: std::collections::BTreeMap<(String, String), super::Frame>,
    tilted: Rigid,
    home_pose: Vec<f64>,
    plane_pose: Vec<f64>,
    feed: Option<(i32, f64)>,
    /// The tool reference frame (set by a `ToolReference` frame based on `ToolCS`); its origin
    /// is the solved tool tip.
    pub tool_reference: Option<super::Frame>,
    /// Overtravel of the solved poses, in stream order.
    pub overtravels: Vec<crate::machine::overtravel::Violation>,
}

/// Movement code of high-feed moves (no programmed feed).
const MOVEMENT_HIGH_FEED: u32 = 15;
/// Movement code whose flags word starts the motions of a [`Movement`].
const MOVEMENT_OF_TARGET_MOVES: u32 = 17;

impl SolverStage {
    /// A stage for a solver; the machine is at home and that pose is kept for movements.
    #[must_use]
    pub fn new(solver: MachineSolver) -> Self {
        let home_pose = solver.part_values();
        SolverStage {
            solver,
            pending: None,
            state: ControllerState::default(),
            frames: std::collections::BTreeMap::new(),
            tilted: Rigid::IDENTITY,
            home_pose,
            plane_pose: Vec::new(),
            feed: None,
            tool_reference: None,
            overtravels: Vec::new(),
        }
    }

    /// The machine model and its current pose.
    #[must_use]
    pub fn solver(&self) -> &MachineSolver {
        &self.solver
    }

    fn frame(&self, tag: &str, base: &str) -> Rigid {
        self.frames
            .get(&(tag.to_string(), base.to_string()))
            .map_or(Rigid::IDENTITY, Rigid::from_frame)
    }

    /// The transform from post coordinates to table coordinates in the current mode.
    #[must_use]
    pub fn post_to_table(&self) -> Rigid {
        let outer = self
            .frame("UserTableAttach", "TableAttach")
            .then_inner(&self.frame("PartReference", "ModelCS").inverse())
            .then_inner(&self.frame("WorkCS", "ModelCS"));
        if self.state.twp_mode == 2 {
            outer.then_inner(&self.tilted)
        } else if self.state.tcp_mode == 2 {
            outer.then_inner(&self.frame("PostOutput", "NCTable"))
        } else {
            outer
        }
    }

    fn tilted_frame(&self, t: TiltedWorkPlane) -> Rigid {
        let r = match t {
            TiltedWorkPlane::Off => return Rigid::IDENTITY,
            TiltedWorkPlane::ByEulerAngles(c, a) => match super::euler::euler_matrix(c, a) {
                Some(r) => r,
                None => return Rigid::IDENTITY,
            },
            TiltedWorkPlane::BySpatialAngles(a) => super::euler::spatial_matrix(a),
            TiltedWorkPlane::ByAlignToPose => {
                let h = self.solver.head_in_table();
                let x = h.apply_vector([1.0, 0.0, 0.0]);
                let z = h.apply_vector([0.0, 0.0, 1.0]);
                return super::Frame::make([0.0; 3], x, z)
                    .map_or(Rigid::IDENTITY, |f| Rigid::from_frame(&f));
            }
        };
        let x = [r[0][0], r[1][0], r[2][0]];
        let z = [r[0][2], r[1][2], r[2][2]];
        super::Frame::make([0.0; 3], x, z).map_or(Rigid::IDENTITY, |f| Rigid::from_frame(&f))
    }

    fn remember_feed(&mut self, r: &Record) {
        match r {
            Record::Linear { feed, flags, .. } | Record::Linear5D { feed, flags, .. } => {
                self.feed = Some(
                    if super::MotionSettings::movement_of(*flags) == MOVEMENT_HIGH_FEED {
                        (0, 0.0)
                    } else {
                        (1, *feed)
                    },
                );
            }
            Record::Helical { feed, .. } => self.feed = Some((1, *feed)),
            _ => {}
        }
    }

    fn movement(&mut self, m: &Movement, out: &mut Vec<Event>) {
        if let Some(f) = m.feedrate {
            self.feed = Some(f);
        }
        let mut pose = self.solver.axis_values();
        let mut point = [None; 3];
        for c in &m.coordinates {
            match c {
                MovementCoordinate::X(v) => point[0] = Some(*v),
                MovementCoordinate::Y(v) => point[1] = Some(*v),
                MovementCoordinate::Z(v) => point[2] = Some(*v),
                MovementCoordinate::Named(n, v) => {
                    if let Some(i) = self.solver.slot_of_name(n) {
                        pose[i] = *v;
                    }
                }
            }
        }
        let target = if m.machine_coords {
            self.solver.move_to(&pose);
            self.solver.tool_tip_in_table()
        } else {
            let to_table = self.post_to_table();
            let mut p = to_table.inverse().apply(self.solver.tool_tip_in_table());
            for (c, v) in p.iter_mut().zip(point) {
                if let Some(v) = v {
                    *c = v;
                }
            }
            let target = to_table.apply(p);
            if self.state.tcp_mode == 2 {
                self.solver.move_to(&pose);
                let _ = self.solver.solve(target);
                target
            } else {
                let saved = self.solver.part_values();
                let stored = if self.state.twp_mode == 2 {
                    self.plane_pose.clone()
                } else {
                    self.home_pose.clone()
                };
                self.solver.set_part_values(&stored);
                let mut with_named = self.solver.axis_values();
                for c in &m.coordinates {
                    if let MovementCoordinate::Named(n, v) = c
                        && let Some(i) = self.solver.slot_of_name(n)
                    {
                        with_named[i] = *v;
                    }
                }
                self.solver.move_to(&with_named);
                let _ = self.solver.solve(target);
                let solved = self.solver.axis_values();
                self.solver.set_part_values(&saved);
                let n = self.solver.solved_slot_count().min(pose.len());
                pose[..n].copy_from_slice(&solved[..n]);
                self.solver.move_to(&pose);
                self.solver.tool_tip_in_table()
            }
        };
        let values = self.solver.axis_values();
        if values.is_empty() {
            return;
        }
        out.push(Event::Record(Record::AxisValues(values)));
        let mut flags = super::MotionSettings(super::MotionSettings::movement_flags(
            MOVEMENT_OF_TARGET_MOVES,
        ));
        flags.set_interpolation_mode(m.interpolation);
        flags.set_rotary_traverse_mode(m.rotary_traverse);
        flags.set_disjoint(m.teleport);
        let axis = self.solver.tool_axis_in_table();
        match m.mode {
            0 => out.push(Event::Record(Record::Rapid5D {
                target,
                axis,
                flags: flags.0,
            })),
            1 => out.push(Event::Record(Record::Linear5D {
                target,
                axis,
                feed: match self.feed {
                    Some((1, f)) => f,
                    _ => 0.0,
                },
                flags: flags.0,
            })),
            _ => {}
        }
    }
}

impl Stage for SolverStage {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        self.state.update(&ev);
        match &ev {
            Event::TiltedWorkPlane(t) => {
                if *t != TiltedWorkPlane::Off {
                    self.tilted = self.tilted_frame(*t);
                    self.plane_pose = self.solver.part_values();
                } else {
                    self.tilted = Rigid::IDENTITY;
                }
            }
            Event::Movement(m) => {
                let m = m.clone();
                self.movement(&m, out);
                return;
            }
            Event::Record(Record::TaggedFrame { tag, base, frame }) => {
                self.frames.insert((tag.clone(), base.clone()), *frame);
                if tag == "ToolReference" && base == "ToolCS" {
                    self.tool_reference = Some(*frame);
                    self.solver.set_tool_tip(frame.origin);
                }
            }
            Event::RetractAlongToolAxisToLimit => {
                if self
                    .solver
                    .solved_limits()
                    .iter()
                    .all(|l| l.range.is_non_range())
                {
                    out.push(issue(
                        ISSUE_RETRACT_WITHOUT_LIMITS,
                        "retracting to the machine limit needs limits on every linear axis; add them to the machine or change the post",
                    ));
                }
            }
            Event::Record(Record::AxisOrdering(o)) => self.solver.set_ordering(o),
            Event::Record(Record::AxisValues(v)) => {
                if v.len() >= 2 && v[0].is_nan() {
                    self.pending = Some(v.clone());
                    return;
                }
                self.solver.move_to(v);
            }
            Event::Record(r) => {
                self.remember_feed(r);
                if let (Some(target), Some(_)) = (target_of(r), motion_direction(r))
                    && let Some(held) = self.pending.take()
                {
                    self.solver.move_to(&held);
                    if let Err(e) = self.solver.solve(target) {
                        out.push(issue(ISSUE_SOLVE_FAILED, &e.to_string()));
                    }
                    let values = self.solver.axis_values();
                    self.overtravels
                        .extend(
                            self.solver
                                .limits()
                                .iter()
                                .zip(&values)
                                .filter_map(|(l, v)| {
                                    crate::machine::overtravel::compute_value_violation(l, *v)
                                }),
                        );
                    out.push(Event::Record(Record::AxisValues(values)));
                }
            }
            _ => {}
        }
        out.push(ev);
    }
}

/// Some(Some(axis)) for 5D motions, Some(None) for 3D motions, None otherwise.
fn motion_direction(r: &Record) -> Option<Option<[f64; 3]>> {
    match r {
        Record::Linear5D { axis, .. } | Record::Rapid5D { axis, .. } => Some(Some(*axis)),
        Record::Linear { .. } | Record::Rapid { .. } | Record::Helical { .. } => Some(None),
        _ => None,
    }
}

/// The context a machine motion was recorded in.
#[derive(Clone, Debug, PartialEq)]
pub struct MotionContext {
    /// Operation id (−1 until set).
    pub operation_id: i32,
    /// Machine id (−1 until set).
    pub machine_id: i32,
    /// NC program id.
    pub nc_program_id: Option<i32>,
    /// Work offset.
    pub work_offset: Option<i32>,
    /// Open patterns, innermost last: (pattern id, instance, −1 until set).
    pub patterns: Vec<(i32, i32)>,
}

impl Default for MotionContext {
    fn default() -> Self {
        MotionContext {
            operation_id: -1,
            machine_id: -1,
            nc_program_id: None,
            work_offset: None,
            patterns: Vec::new(),
        }
    }
}

impl MotionContext {
    fn is_valid(&self) -> bool {
        self.operation_id >= 0
            && self.machine_id >= 0
            && self.patterns.last().is_none_or(|p| p.1 >= 0)
    }
}

/// One recorded machine motion: an operation section with its context, the axis ordering and
/// the first axis values after the section start.
#[derive(Clone, Debug, PartialEq)]
pub struct MachineMotion {
    /// Context at the section start.
    pub context: MotionContext,
    /// Axis ordering.
    pub ordering: Vec<(String, String)>,
    /// Recorded axis values (at most one entry).
    pub entities: Vec<Vec<f64>>,
}

/// The end of the read-side pipeline: records one motion per operation section. It forwards
/// nothing. A section start in an invalid context (no operation or machine id, or an open
/// pattern without an instance) stops it for the rest of the stream.
#[derive(Debug)]
pub struct MachineMotionRecorder {
    context: MotionContext,
    ordering: Vec<(String, String)>,
    open: Option<MachineMotion>,
    armed: bool,
    motions: Vec<MachineMotion>,
    is_ok: bool,
}

impl Default for MachineMotionRecorder {
    fn default() -> Self {
        MachineMotionRecorder {
            context: MotionContext::default(),
            ordering: Vec::new(),
            open: None,
            armed: false,
            motions: Vec::new(),
            is_ok: true,
        }
    }
}

impl MachineMotionRecorder {
    /// Every recorded motion.
    #[must_use]
    pub fn motion_range(&self) -> &[MachineMotion] {
        &self.motions
    }

    /// False once an invalid context stopped recording.
    #[must_use]
    pub fn is_ok(&self) -> bool {
        self.is_ok
    }
}

impl Stage for MachineMotionRecorder {
    fn process(&mut self, ev: Event, _out: &mut Vec<Event>) {
        if !self.is_ok {
            return;
        }
        let Event::Record(r) = ev else {
            return;
        };
        match r {
            Record::MachineId(id) => self.context.machine_id = id,
            Record::NcProgramId(id) => self.context.nc_program_id = Some(id),
            Record::OperationId(id) => self.context.operation_id = id,
            Record::WorkOffset(w) => self.context.work_offset = Some(w),
            Record::PatternOpen(n) => self.context.patterns.push((n, -1)),
            Record::PatternChildInstance(i) => {
                if let Some(top) = self.context.patterns.last_mut() {
                    top.1 = i;
                }
            }
            Record::PatternClose(_) => {
                self.context.patterns.pop();
            }
            Record::AxisOrdering(o) => {
                if let Some(m) = self.open.as_mut() {
                    m.ordering.clone_from(&o);
                }
                self.ordering = o;
            }
            Record::Section(t) => {
                if !self.context.is_valid() {
                    self.is_ok = false;
                    return;
                }
                if t == SectionType::Operation {
                    self.open = Some(MachineMotion {
                        context: self.context.clone(),
                        ordering: self.ordering.clone(),
                        entities: Vec::new(),
                    });
                    self.armed = true;
                }
            }
            Record::AxisValues(v) => {
                if self.armed
                    && let Some(m) = self.open.as_mut()
                {
                    m.entities.push(v);
                    self.armed = false;
                }
            }
            Record::SectionEnd => {
                if let Some(m) = self.open.take() {
                    self.motions.push(m);
                }
                self.armed = false;
            }
            _ => {}
        }
    }
}

/// Keeps the error issues (code and text, in arrival order) and drops issue records; warnings
/// (code 19) are not kept. Everything else is forwarded.
#[derive(Debug, Default)]
pub struct IssueChecking {
    errors: Vec<(i32, String)>,
}

impl IssueChecking {
    /// The error issues.
    #[must_use]
    pub fn simulation_error_range(&self) -> &[(i32, String)] {
        &self.errors
    }
}

impl Stage for IssueChecking {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        if let Event::Record(Record::Issue { code, text }) = &ev {
            if severity_of_issue(*code) == 3 {
                self.errors.push((*code, text.clone()));
            }
            return;
        }
        out.push(ev);
    }
}

/// The post-side chain: catch-errors, radius compensation, the solver and turning threading, in
/// that order; its output goes to the stream writer. It exists only with a machine solver;
/// without one the records go to the writer unchanged. Either way the first record of the
/// stream is preceded by `ApiVersion 1 0` unless it is an `ApiVersion` itself, and the context
/// and tool records reach the writer as bare `NCContext`/`NCTool` lines.
#[derive(Debug)]
pub struct ProcessingChain {
    /// Mode checks.
    pub catch_errors: CatchErrors,
    /// Radius compensation.
    pub compensation: super::radius::RadiusCompensation,
    /// Solver; `None` when no chain is built (records pass straight to the writer).
    pub solver: Option<SolverStage>,
    /// Turning threads.
    pub threading: TurningThreading,
    started: bool,
    output: Vec<Record>,
}

/// Issue code when the post's axis ordering cannot be built on the machine.
pub const ISSUE_ORDERING_FAILED: i32 = 5;
/// Issue code when the machine's solver does not fit the post's axis ordering.
pub const ISSUE_SOLVER_INCOMPATIBLE: i32 = 7;

impl ProcessingChain {
    /// The chain around a machine solver, or a plain pass-through to the writer without one.
    #[must_use]
    pub fn new(solver: Option<MachineSolver>) -> Self {
        let spindle = solver
            .as_ref()
            .and_then(MachineSolver::table_spindle_part_id);
        ProcessingChain {
            catch_errors: CatchErrors::default(),
            compensation: super::radius::RadiusCompensation::default(),
            solver: solver.map(SolverStage::new),
            threading: TurningThreading::new(spindle),
            started: false,
            output: Vec::new(),
        }
    }

    /// The post's set-up: with a machine solver and the post's axis ordering ((name, part id)
    /// pairs), builds the chain; an ordering naming a part the machine lacks sends issue 5 and a
    /// solver whose driven slots are not linear in that ordering sends issue 7, and either way
    /// no chain is built.
    #[must_use]
    pub fn for_post(solver: Option<MachineSolver>, ordering: &[(String, String)]) -> Self {
        let Some(mut solver) = solver else {
            return ProcessingChain::new(None);
        };
        solver.set_ordering(ordering);
        let refused = if solver.axis_values().len() != ordering.len() || ordering.is_empty() {
            Some((
                ISSUE_ORDERING_FAILED,
                "the axis ordering does not match the machine",
            ))
        } else if !solver.is_compatible() {
            Some((
                ISSUE_SOLVER_INCOMPATIBLE,
                "the machine's solver does not fit the axis ordering",
            ))
        } else {
            None
        };
        match refused {
            Some((code, text)) => {
                let mut c = ProcessingChain::new(None);
                c.push(issue(code, text));
                c
            }
            None => ProcessingChain::new(Some(solver)),
        }
    }

    fn stages(&mut self) -> Vec<&mut dyn Stage> {
        let Some(solver) = self.solver.as_mut() else {
            return Vec::new();
        };
        vec![
            &mut self.catch_errors,
            &mut self.compensation,
            solver,
            &mut self.threading,
        ]
    }

    fn collect(&mut self, events: Vec<Event>) {
        for ev in events {
            match ev {
                Event::Record(r) => self.output.push(r),
                Event::NcContext(_) => self.output.push(Record::NcContext),
                Event::NcTool(_) => self.output.push(Record::NcTool),
                _ => {}
            }
        }
    }

    fn run(&mut self, mut events: Vec<Event>) {
        self.catch_errors.compensating = self.compensation.is_compensating();
        for stage in self.stages() {
            let mut next = Vec::new();
            for ev in events {
                stage.process(ev, &mut next);
            }
            events = next;
        }
        self.collect(events);
    }

    /// Feeds one event.
    pub fn push(&mut self, ev: Event) {
        if !self.started {
            self.started = true;
            if !matches!(ev, Event::Record(Record::ApiVersion(..))) {
                self.run(vec![Event::Record(Record::ApiVersion(1, 0))]);
            }
        }
        self.run(vec![ev]);
    }

    /// Closes the chain and returns the records for the writer (moves still held by the
    /// compensation stage are discarded).
    pub fn finish(&mut self) -> Vec<Record> {
        let n = self.stages().len();
        for i in 0..n {
            let mut out = Vec::new();
            self.stages()[i].finish(&mut out);
            let mut events = out;
            for stage in self.stages().into_iter().skip(i + 1) {
                let mut next = Vec::new();
                for ev in events {
                    stage.process(ev, &mut next);
                }
                events = next;
            }
            self.collect(events);
        }
        std::mem::take(&mut self.output)
    }
}

/// The read side of a finished stream: one pass feeds tool insertion (its output is what the
/// data store receives), a second, independent pass feeds issue checking and then the motion
/// recorder.
#[derive(Debug, Default)]
pub struct ReadSide {
    /// Tool insertion.
    pub tool_insertion: NcToolInsertion,
    /// Issue collector.
    pub issues: IssueChecking,
    /// Motion recorder.
    pub motions: MachineMotionRecorder,
    /// Events for the data store.
    pub store: Vec<Event>,
}

impl ReadSide {
    /// Feeds the records of one read stream through both pipelines.
    pub fn load(&mut self, records: &[Record]) {
        for r in records {
            self.tool_insertion
                .process(Event::Record(r.clone()), &mut self.store);
        }
        for r in records {
            let mut next = Vec::new();
            self.issues.process(Event::Record(r.clone()), &mut next);
            let mut sink = Vec::new();
            for ev in next {
                self.motions.process(ev, &mut sink);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn chain() -> ProcessingChain {
        ProcessingChain::new(Some(crate::machine::solver::tests::trunnion()))
    }

    fn codes(out: &[Record]) -> Vec<i32> {
        out.iter()
            .filter_map(|r| match r {
                Record::Issue { code, .. } => Some(*code),
                _ => None,
            })
            .collect()
    }

    fn lin(x: f64, y: f64) -> Event {
        Event::Record(Record::Linear {
            target: [x, y, 0.0],
            feed: 100.0,
            flags: 0,
        })
    }

    #[test]
    fn tilted_plane_with_tcp_is_an_error() {
        let mut c = chain();
        c.push(Event::TcpMode(true));
        let plane = TiltedWorkPlane::ByEulerAngles(18, [0.0; 3]);
        c.push(Event::TiltedWorkPlane(plane));
        // Turning the plane off never raises 14.
        c.push(Event::TiltedWorkPlane(TiltedWorkPlane::Off));
        let out = c.finish();
        assert_eq!(out[0], Record::ApiVersion(1, 0));
        assert_eq!(codes(&out), vec![ISSUE_TWP_WITH_TCP]);
        // The event still passes: the plane was set, then turned off.
        assert_eq!(c.catch_errors.state.twp_mode, 1);
        assert_eq!(c.catch_errors.state.tcp_mode, 2);
    }

    #[test]
    fn mode_changes_under_compensation_have_their_own_codes() {
        let mut c = chain();
        c.push(Event::Record(Record::Section(SectionType::Operation)));
        c.push(lin_f(0.0, 0.0, crate::sim::radius::FLAG_LEFT));
        c.push(Event::TcpMode(false));
        c.push(Event::TiltedWorkPlane(TiltedWorkPlane::ByAlignToPose));
        assert_eq!(
            codes(&c.finish()),
            vec![ISSUE_TCP_DURING_COMPENSATION, ISSUE_TWP_DURING_COMPENSATION]
        );
    }

    fn lin_f(x: f64, y: f64, flags: u32) -> Event {
        Event::Record(Record::Linear {
            target: [x, y, 0.0],
            feed: 100.0,
            flags,
        })
    }

    #[test]
    fn radius_compensation_offsets_and_trims_inside_corners() {
        let left = crate::sim::radius::FLAG_LEFT;
        let mut c = chain();
        c.push(Event::Record(Record::Section(SectionType::Operation)));
        c.push(Event::NcTool(crate::sim::radius::SimTool {
            number: 1,
            diameter: 2.0,
            ..crate::sim::radius::SimTool::default()
        }));
        c.push(lin(0.0, 0.0));
        c.push(lin_f(10.0, 0.0, left));
        c.push(lin_f(10.0, 10.0, left));
        // Mode changes overtake held moves.
        c.push(Event::TcpMode(true));
        c.push(lin(20.0, 10.0));
        let out = c.finish();
        let targets: Vec<[f64; 3]> = out.iter().filter_map(target_of).collect();
        assert_eq!(
            targets,
            vec![
                [0.0, 0.0, 0.0],
                [9.0, 0.0, 0.0],
                [9.0, 10.0, 0.0],
                [20.0, 10.0, 0.0]
            ]
        );
        let issue = out
            .iter()
            .position(|r| matches!(r, Record::Issue { code: 16, .. }))
            .unwrap();
        // After the version line, the section, the tool line and the first move.
        assert_eq!(out[2], Record::NcTool);
        assert_eq!(issue, 4);
        // The side bits are cleared on everything written.
        assert!(out.iter().all(|r| !matches!(
            r,
            Record::Linear { flags, .. } if flags & crate::sim::radius::FLAG_SIDE_MASK != 0
        )));
    }

    fn values_of(out: &[Event]) -> Vec<Vec<f64>> {
        out.iter()
            .filter_map(|e| match e {
                Event::Record(Record::AxisValues(v)) => Some(v.clone()),
                _ => None,
            })
            .collect()
    }

    fn threading(kind: i32, tool: crate::sim::radius::SimTool) -> (TurningThreading, Vec<Event>) {
        let mut s = TurningThreading::new(Some("c".into()));
        let mut out = Vec::new();
        s.process(
            Event::NcContext(crate::sim::radius::SimContext {
                kind,
                inches: false,
            }),
            &mut out,
        );
        s.process(Event::NcTool(tool), &mut out);
        s.process(
            Event::Record(Record::AxisOrdering(vec![
                ("X".into(), "x".into()),
                ("Z".into(), "z".into()),
                ("C".into(), "c".into()),
            ])),
            &mut out,
        );
        out.clear();
        (s, out)
    }

    fn pitch_tool(pitch: f64, inches: bool) -> crate::sim::radius::SimTool {
        crate::sim::radius::SimTool {
            tool_type: crate::tool::ToolType::TurningThreading,
            thread_pitch: pitch,
            inches,
            ..crate::sim::radius::SimTool::default()
        }
    }

    #[test]
    fn threading_turns_the_spindle_with_z_at_the_pitch() {
        let (mut s, mut out) = threading(1, pitch_tool(2.0, false));
        let cmd = |c| Event::Record(Record::Command(c));
        let av = |v: Vec<f64>| Event::Record(Record::AxisValues(v));
        s.process(cmd(5), &mut out);
        s.process(av(vec![10.0, 0.0, 99.0]), &mut out);
        s.process(cmd(12), &mut out);
        // Synchronised: values are held with the spindle at the accumulated angle.
        s.process(av(vec![10.0, -4.0, 99.0]), &mut out);
        s.process(av(vec![10.0, -5.0, 99.0]), &mut out);
        assert_eq!(values_of(&out), vec![vec![10.0, 0.0, 99.0]]);
        // A linear move sends the held values first, with the shortest rotary traverse.
        let programmed = {
            let mut f = crate::sim::MotionSettings(0);
            f.set_rotary_traverse_mode(true);
            f.0
        };
        let line = Event::Record(Record::Linear {
            target: [10.0, 0.0, -5.0],
            feed: 1.0,
            flags: programmed,
        });
        out.clear();
        s.process(line.clone(), &mut out);
        // 5 mm at a 2 mm pitch with the spindle positive: 2.5 turns.
        assert_eq!(
            out[0],
            Event::Record(Record::AxisValues(vec![10.0, -5.0, 900.0]))
        );
        let Event::Record(Record::Linear { flags, .. }) = out[1] else {
            panic!("{out:?}");
        };
        assert_eq!(crate::sim::MotionSettings(flags).rotary_traverse_mode(), 0);
        // The held values stay held and go again before the next move.
        out.clear();
        s.process(line, &mut out);
        assert_eq!(values_of(&out), vec![vec![10.0, -5.0, 900.0]]);
        // Ending synchronisation with the spindle on returns the spindle to 0 at the last point.
        out.clear();
        s.process(cmd(13), &mut out);
        assert_eq!(out[0], av(vec![10.0, -5.0, 0.0]));
        let Event::Record(Record::Rapid { target, flags }) = out[1] else {
            panic!("{out:?}");
        };
        assert_eq!(target, [10.0, 0.0, -5.0]);
        let f = crate::sim::MotionSettings(flags);
        assert_eq!((f.movement(), f.is_disjoint()), (17, true));
        assert_eq!(out[2], cmd(13));
    }

    #[test]
    fn threading_direction_unit_and_tool_rules() {
        let cmd = |c| Event::Record(Record::Command(c));
        let av = |v: Vec<f64>| Event::Record(Record::AxisValues(v));
        let line = Event::Record(Record::Linear {
            target: [0.0; 3],
            feed: 1.0,
            flags: 0,
        });
        // Command 4 turns negative; an inch pitch is converted to mm.
        let (mut s, mut out) = threading(1, pitch_tool(0.1, true));
        s.process(cmd(4), &mut out);
        s.process(av(vec![0.0, 0.0, 0.0]), &mut out);
        s.process(cmd(12), &mut out);
        s.process(av(vec![0.0, 2.54, 5.0]), &mut out);
        out.clear();
        s.process(line.clone(), &mut out);
        assert_eq!(values_of(&out), vec![vec![0.0, 2.54, -360.0]]);
        // Synchronised without any held values: the linear move is dropped.
        let (mut s, mut out) = threading(1, pitch_tool(2.0, false));
        s.process(cmd(12), &mut out);
        out.clear();
        s.process(line.clone(), &mut out);
        assert!(out.is_empty());
        // A live mill in a milling context is no turning tool: values pass unchanged.
        let mill = crate::sim::radius::SimTool {
            tool_type: crate::tool::ToolType::FlatEndMill,
            thread_pitch: 1.0,
            ..crate::sim::radius::SimTool::default()
        };
        let (mut s, mut out) = threading(0, mill);
        s.process(cmd(12), &mut out);
        s.process(av(vec![0.0, 3.0, 7.0]), &mut out);
        assert_eq!(values_of(&out), vec![vec![0.0, 3.0, 7.0]]);
        // The same mill with its live flag off is a turning tool.
        let (mut s, mut out) = threading(
            0,
            crate::sim::radius::SimTool {
                live: false,
                ..mill
            },
        );
        s.process(cmd(12), &mut out);
        out.clear();
        s.process(av(vec![0.0, 3.0, 7.0]), &mut out);
        assert!(out.is_empty());
        // Command 7 with a turning tool ends synchronisation and drops held values.
        s.process(cmd(7), &mut out);
        out.clear();
        s.process(line, &mut out);
        assert!(values_of(&out).is_empty());
        assert_eq!(out.len(), 1);
    }

    #[test]
    fn no_solver_means_no_chain() {
        let mut c = ProcessingChain::new(None);
        c.push(Event::Record(Record::Section(SectionType::Operation)));
        c.push(lin_f(1.0, 0.0, crate::sim::radius::FLAG_LEFT));
        c.push(Event::NcContext(crate::sim::radius::SimContext::default()));
        let out = c.finish();
        assert_eq!(
            out,
            vec![
                Record::ApiVersion(1, 0),
                Record::Section(SectionType::Operation),
                Record::Linear {
                    target: [1.0, 0.0, 0.0],
                    feed: 100.0,
                    flags: crate::sim::radius::FLAG_LEFT,
                },
                Record::NcContext,
            ]
        );
        // An explicit version record is not doubled.
        let mut c = ProcessingChain::new(None);
        c.push(Event::Record(Record::ApiVersion(1, 0)));
        assert_eq!(c.finish(), vec![Record::ApiVersion(1, 0)]);
    }

    #[test]
    fn post_setup_checks_the_ordering_and_the_solver() {
        let solver = || crate::machine::solver::tests::trunnion();
        let o = |list: &[(&str, &str)]| -> Vec<(String, String)> {
            list.iter()
                .map(|(n, i)| (n.to_string(), i.to_string()))
                .collect()
        };
        let good = o(&[("X", "x"), ("Y", "y"), ("Z", "z"), ("A", "a"), ("C", "c")]);
        assert!(
            ProcessingChain::for_post(Some(solver()), &good)
                .solver
                .is_some()
        );
        let mut c = ProcessingChain::for_post(Some(solver()), &o(&[("X", "x"), ("Q", "q")]));
        assert!(c.solver.is_none());
        assert_eq!(codes(&c.finish()), vec![ISSUE_ORDERING_FAILED]);
        let rotary_first = o(&[("A", "a"), ("C", "c"), ("X", "x"), ("Y", "y"), ("Z", "z")]);
        let mut c = ProcessingChain::for_post(Some(solver()), &rotary_first);
        assert!(c.solver.is_none());
        assert_eq!(codes(&c.finish()), vec![ISSUE_SOLVER_INCOMPATIBLE]);
        assert!(ProcessingChain::for_post(None, &good).solver.is_none());
    }

    #[test]
    fn solver_stage_solves_only_held_values() {
        let solver = crate::machine::solver::tests::trunnion();
        let mut c = ProcessingChain::new(Some(solver));
        let ordering: Vec<(String, String)> = ["x", "y", "z", "a", "c"]
            .iter()
            .map(|i| (i.to_uppercase(), i.to_string()))
            .collect();
        c.push(Event::Record(Record::MachineId(1)));
        c.push(Event::Record(Record::OperationId(7)));
        c.push(Event::Record(Record::Section(SectionType::Operation)));
        c.push(Event::Record(Record::AxisOrdering(ordering.clone())));
        // A motion with nothing held passes unchanged, without axis values.
        c.push(Event::Record(Record::Rapid {
            target: [1.0, 2.0, 3.0],
            flags: 0,
        }));
        // Plain axis values move the machine and are forwarded.
        c.push(Event::Record(Record::AxisValues(vec![
            0.0, 0.0, 0.0, 0.0, 30.0,
        ])));
        // Held values: solved on the next motion, rotaries taken from them.
        c.push(Event::Record(Record::AxisValues(vec![
            f64::NAN,
            f64::NAN,
            f64::NAN,
            0.0,
            0.0,
        ])));
        c.push(lin(1.0, 2.0));
        // A failing solve is reported and its values still forwarded.
        c.push(Event::Record(Record::AxisValues(vec![f64::NAN, 0.0])));
        c.push(Event::Record(Record::AxisValues(vec![
            f64::NAN,
            f64::NAN,
            f64::NAN,
            0.0,
            0.0,
        ])));
        c.push(Event::Record(Record::Linear {
            target: [f64::INFINITY, 0.0, 0.0],
            feed: 100.0,
            flags: 0,
        }));
        let out = c.finish();
        assert!(!out.contains(&Record::Command(9)));
        assert!(out.contains(&Record::AxisOrdering(ordering)));
        let values: Vec<&Vec<f64>> = out
            .iter()
            .filter_map(|r| match r {
                Record::AxisValues(v) => Some(v),
                _ => None,
            })
            .collect();
        assert_eq!(values.len(), 3);
        assert_eq!(values[0], &vec![0.0, 0.0, 0.0, 0.0, 30.0]);
        // The tool tip sits at the head origin: X and Y move the part the opposite way.
        assert_eq!(values[1], &vec![-1.0, -2.0, 0.0, 0.0, 0.0]);
        assert!(values[2][0].is_nan() || values[2][0].is_infinite());
        assert_eq!(codes(&out), vec![ISSUE_SOLVE_FAILED]);
        // The axis values come right before their motion.
        let i = out
            .iter()
            .position(|r| r == &Record::AxisValues(vec![-1.0, -2.0, 0.0, 0.0, 0.0]))
            .unwrap();
        assert!(matches!(out[i + 1], Record::Linear { .. }));
        // Read back: one motion for the operation section, with the first axis values after
        // its start; the solve failure is the only error kept.
        let mut read = ReadSide::default();
        let mut records = out.clone();
        records.push(Record::SectionEnd);
        read.load(&records);
        let motions = read.motions.motion_range();
        assert_eq!(motions.len(), 1);
        assert_eq!(motions[0].context.operation_id, 7);
        assert_eq!(motions[0].entities, vec![vec![0.0, 0.0, 0.0, 0.0, 30.0]]);
        // The ordering arrived after the section start and is applied to the open motion.
        assert_eq!(motions[0].ordering.len(), 5);
        let errors = read.issues.simulation_error_range();
        assert_eq!(errors.len(), 1);
        assert_eq!(errors[0].0, ISSUE_SOLVE_FAILED);
    }

    #[test]
    fn retract_to_limit_without_linear_limits() {
        let text = crate::machine::solver::tests::TRUNNION
            .replace(", \"min\": -300, \"max\": 300", "")
            .replace(", \"min\": -200, \"max\": 200", "")
            .replace(", \"min\": -400, \"max\": 0", "");
        let d = crate::machine::MachineDefinition::from_json_text(&text).unwrap();
        let mut solver = MachineSolver::new(&d, None).unwrap().unwrap();
        solver.set_ordering(&[
            ("X".into(), "x".into()),
            ("Y".into(), "y".into()),
            ("Z".into(), "z".into()),
        ]);
        let mut c = ProcessingChain::new(Some(solver));
        c.push(Event::RetractAlongToolAxisToLimit);
        assert!(matches!(c.finish()[1], Record::Issue { code: 23, .. }));
        let mut c = chain();
        c.push(Event::RetractAlongToolAxisToLimit);
        assert!(
            c.finish()
                .iter()
                .all(|r| !matches!(r, Record::Issue { .. }))
        );
    }

    fn trunnion_chain() -> ProcessingChain {
        let mut c = chain();
        let ordering: Vec<(String, String)> = ["x", "y", "z", "a", "c"]
            .iter()
            .map(|i| (i.to_uppercase(), i.to_string()))
            .collect();
        c.push(Event::Record(Record::AxisOrdering(ordering)));
        c
    }

    fn movement(machine: bool, mode: i32, coordinates: Vec<MovementCoordinate>) -> Event {
        Event::Movement(Movement {
            machine_coords: machine,
            mode,
            feedrate: None,
            teleport: false,
            interpolation: 0,
            rotary_traverse: false,
            coordinates,
        })
    }

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    #[test]
    fn machine_coordinate_movement_applies_named_axes() {
        let mut c = trunnion_chain();
        c.push(movement(
            true,
            0,
            vec![
                MovementCoordinate::Named("Z".into(), -20.0),
                MovementCoordinate::X(5.0),
                MovementCoordinate::Named("Q".into(), 1.0),
            ],
        ));
        let out = c.finish();
        assert_eq!(out[2], Record::AxisValues(vec![0.0, 0.0, -20.0, 0.0, 0.0]));
        let Record::Rapid5D {
            target,
            axis,
            flags,
        } = out[3]
        else {
            panic!("{:?}", out[3]);
        };
        assert!(close(target, [0.0, 0.0, -20.0]));
        assert!(close(axis, [0.0, 0.0, 1.0]));
        assert_eq!(flags, 0x10004);
        assert_eq!(out.len(), 4);
        // Without an ordering nothing is forwarded.
        let mut c = chain();
        let mut s = crate::machine::solver::tests::trunnion();
        s.set_ordering(&[]);
        c.solver = Some(SolverStage::new(s));
        c.push(movement(true, 0, vec![]));
        assert_eq!(c.finish(), vec![Record::ApiVersion(1, 0)]);
    }

    #[test]
    fn work_coordinate_movement_with_tcp_solves_the_target() {
        let mut c = trunnion_chain();
        c.push(Event::TcpMode(true));
        c.push(Event::Movement(Movement {
            machine_coords: false,
            mode: 1,
            feedrate: Some((1, 500.0)),
            teleport: true,
            interpolation: 1,
            rotary_traverse: true,
            coordinates: vec![
                MovementCoordinate::X(1.0),
                MovementCoordinate::Y(2.0),
                MovementCoordinate::Z(3.0),
            ],
        }));
        let out = c.finish();
        assert_eq!(out[2], Record::AxisValues(vec![-1.0, -2.0, 3.0, 0.0, 0.0]));
        let Record::Linear5D {
            target,
            feed,
            flags,
            ..
        } = out[3]
        else {
            panic!("{:?}", out[3]);
        };
        assert!(close(target, [1.0, 2.0, 3.0]));
        assert_eq!(feed, 500.0);
        let f = crate::sim::MotionSettings(flags);
        assert!(f.is_disjoint());
        assert_eq!(
            (
                f.interpolation_mode(),
                f.rotary_traverse_mode(),
                f.movement()
            ),
            (1, 1, 17)
        );
    }

    #[test]
    fn work_coordinate_movement_without_tcp_starts_from_the_stored_pose() {
        let mut c = trunnion_chain();
        c.push(Event::Record(Record::AxisValues(vec![
            0.0, 0.0, 0.0, 0.0, 0.0,
        ])));
        // A high-feed linear move leaves no programmed feed.
        c.push(Event::Record(Record::Linear {
            target: [0.0; 3],
            feed: 300.0,
            flags: crate::sim::MotionSettings::movement_flags(15),
        }));
        c.push(movement(
            false,
            1,
            vec![
                MovementCoordinate::X(10.0),
                MovementCoordinate::Named("C".into(), 90.0),
            ],
        ));
        let out = c.finish();
        let Record::AxisValues(v) = &out[4] else {
            panic!("{:?}", out[4]);
        };
        assert_eq!(v[4], 90.0);
        let Record::Linear5D { target, feed, .. } = out[5] else {
            panic!("{:?}", out[5]);
        };
        assert!(close(target, [10.0, 0.0, 0.0]), "{target:?}");
        assert_eq!(feed, 0.0);
        // The pose kept by the machine is the forwarded one.
        assert_eq!(&c.solver.as_ref().unwrap().solver().axis_values(), v);
    }

    #[test]
    fn tilted_plane_places_post_points() {
        let mut c = trunnion_chain();
        c.push(Event::Record(Record::TaggedFrame {
            tag: "WorkCS".into(),
            base: "ModelCS".into(),
            frame: crate::sim::Frame {
                origin: [0.0, 0.0, 5.0],
                x: [1.0, 0.0, 0.0],
                z: [0.0, 0.0, 1.0],
            },
        }));
        c.push(Event::TiltedWorkPlane(TiltedWorkPlane::ByEulerAngles(
            18,
            [0.0, 0.0, std::f64::consts::FRAC_PI_2],
        )));
        let s = c.solver.as_ref().unwrap();
        // The plane turned TCP from unknown to off.
        assert_eq!((s.state.tcp_mode, s.state.twp_mode), (1, 2));
        assert!(close(
            s.post_to_table().apply([1.0, 0.0, 0.0]),
            [0.0, 1.0, 5.0]
        ));
        c.push(movement(
            false,
            0,
            vec![
                MovementCoordinate::X(1.0),
                MovementCoordinate::Y(0.0),
                MovementCoordinate::Z(0.0),
            ],
        ));
        let out = c.finish();
        let Some(Record::Rapid5D { target, .. }) = out.last() else {
            panic!("{out:?}");
        };
        assert!(close(*target, [0.0, 1.0, 5.0]));
    }
}
