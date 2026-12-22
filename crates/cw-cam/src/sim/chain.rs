//! The simulation stream processing chain: mode checks, controller state, cutter radius
//! compensation, turning-thread spindle handling, tool insertion, the kinematic solver, motion
//! recording and issue collection, in the original's stage order.
//!
//! Events that never reach the text stream (TCP and tilted-work-plane changes, compensation,
//! retract to limit, tool changes) travel as [`Event`] variants next to the stream records.
//! Issue codes: 14 for a tilted work plane started while TCP is active, 16 and 17 for a TCP or
//! tilted-work-plane change while radius compensation is active, 8 for a failed solve and 23
//! for a retract to limit without linear limits. Overtravel is not an issue: the solver stage
//! collects it separately.

use super::{
    ISSUE_RETRACT_WITHOUT_LIMITS, ISSUE_SOLVE_FAILED, Record, SectionType, severity_of_issue,
};
use crate::machine::solver::MachineSolver;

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
    /// By Euler angles.
    ByEulerAngles([f64; 3]),
    /// By spatial angles.
    BySpatialAngles([f64; 3]),
    /// Aligned to the current pose.
    ByAlignToPose,
}

/// Cutter compensation side.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Compensation {
    /// Off.
    Off,
    /// Tool left of the path.
    Left,
    /// Tool right of the path.
    Right,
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
    /// Cutter compensation change with the tool radius.
    Compensation(Compensation, f64),
    /// Retract along the tool axis to the machine limit.
    RetractAlongToolAxisToLimit,
    /// Tool change: number and whether it is a turning tool.
    ToolChange(i32, bool),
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

/// Rejects a tilted work plane started while TCP is active.
#[derive(Debug, Default)]
pub struct CatchErrors {
    tcp: bool,
}

impl Stage for CatchErrors {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        match &ev {
            Event::TcpMode(on) => self.tcp = *on,
            Event::TiltedWorkPlane(t) if *t != TiltedWorkPlane::Off && self.tcp => {
                out.push(issue(
                    ISSUE_TWP_WITH_TCP,
                    "a tilted work plane cannot start while TCP is active; fix the post configuration",
                ));
                return;
            }
            _ => {}
        }
        out.push(ev);
    }
}

/// Tracks the TCP mode and tilted work plane.
#[derive(Debug, Default)]
pub struct ControllerState {
    /// TCP active.
    pub tcp_mode: bool,
    /// Current tilted work plane.
    pub tilted_work_plane: TiltedWorkPlane,
}

impl Stage for ControllerState {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        match &ev {
            Event::TcpMode(on) => self.tcp_mode = *on,
            Event::TiltedWorkPlane(t) => self.tilted_work_plane = *t,
            _ => {}
        }
        out.push(ev);
    }
}

/// Offsets linear XY moves by the tool radius while compensation is on, joining consecutive
/// offset segments at the intersection of their offset lines; refuses TCP and work plane
/// changes while active.
#[derive(Debug)]
pub struct RadiusCompensation {
    side: Compensation,
    radius: f64,
    last: Option<[f64; 3]>,
    pending: Option<(Record, [f64; 3], [f64; 3])>,
}

impl Default for RadiusCompensation {
    fn default() -> Self {
        RadiusCompensation {
            side: Compensation::Off,
            radius: 0.0,
            last: None,
            pending: None,
        }
    }
}

fn offset_segment(a: [f64; 3], b: [f64; 3], d: f64) -> ([f64; 3], [f64; 3]) {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l = dx.hypot(dy);
    if l < 1e-12 {
        return (a, b);
    }
    let (nx, ny) = (-dy / l * d, dx / l * d);
    ([a[0] + nx, a[1] + ny, a[2]], [b[0] + nx, b[1] + ny, b[2]])
}

fn line_intersection(p1: [f64; 3], p2: [f64; 3], q1: [f64; 3], q2: [f64; 3]) -> Option<[f64; 2]> {
    let (r, s) = (
        [p2[0] - p1[0], p2[1] - p1[1]],
        [q2[0] - q1[0], q2[1] - q1[1]],
    );
    let den = r[0] * s[1] - r[1] * s[0];
    if den.abs() < 1e-12 {
        return None;
    }
    let t = ((q1[0] - p1[0]) * s[1] - (q1[1] - p1[1]) * s[0]) / den;
    Some([p1[0] + t * r[0], p1[1] + t * r[1]])
}

impl RadiusCompensation {
    fn signed(&self) -> f64 {
        match self.side {
            Compensation::Left => self.radius,
            Compensation::Right => -self.radius,
            Compensation::Off => 0.0,
        }
    }

    fn flush(&mut self, out: &mut Vec<Event>) {
        if let Some((rec, _, end)) = self.pending.take() {
            out.push(Event::Record(with_target(rec, end)));
        }
    }
}

fn target_of(r: &Record) -> Option<[f64; 3]> {
    match r {
        Record::Linear { target, .. }
        | Record::Linear5D { target, .. }
        | Record::Rapid { target, .. }
        | Record::Rapid5D { target, .. } => Some(*target),
        Record::Helical { end, .. } => Some(*end),
        _ => None,
    }
}

fn with_target(mut r: Record, p: [f64; 3]) -> Record {
    match &mut r {
        Record::Linear { target, .. }
        | Record::Linear5D { target, .. }
        | Record::Rapid { target, .. }
        | Record::Rapid5D { target, .. } => *target = p,
        Record::Helical { end, .. } => *end = p,
        _ => {}
    }
    r
}

impl Stage for RadiusCompensation {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        match ev {
            Event::Compensation(side, radius) => {
                self.flush(out);
                self.side = side;
                self.radius = radius;
                out.push(Event::Compensation(side, radius));
            }
            Event::TcpMode(_) if self.side != Compensation::Off => {
                out.push(issue(
                    ISSUE_TCP_DURING_COMPENSATION,
                    "TCP mode cannot change while radius compensation is active",
                ));
            }
            Event::TiltedWorkPlane(_) if self.side != Compensation::Off => {
                out.push(issue(
                    ISSUE_TWP_DURING_COMPENSATION,
                    "the tilted work plane cannot change while radius compensation is active",
                ));
            }
            Event::Record(r @ Record::Linear { .. }) if self.side != Compensation::Off => {
                let to = target_of(&r).unwrap_or([0.0; 3]);
                let Some(from) = self.last.replace(to) else {
                    out.push(Event::Record(r));
                    return;
                };
                let (s, e) = offset_segment(from, to, self.signed());
                if let Some((prev, ps, pe)) = self.pending.take() {
                    let corner =
                        line_intersection(ps, pe, s, e).map_or(pe, |c| [c[0], c[1], pe[2]]);
                    out.push(Event::Record(with_target(prev, corner)));
                }
                self.pending = Some((r, s, e));
            }
            Event::Record(r) => {
                self.flush(out);
                if let Some(t) = target_of(&r) {
                    self.last = Some(t);
                }
                out.push(Event::Record(r));
            }
            other => out.push(other),
        }
    }

    fn finish(&mut self, out: &mut Vec<Event>) {
        self.flush(out);
    }
}

/// While speed-feed synchronisation is active with a turning tool, the turning spindle axis
/// value is set back to zero so threads are simulated without accumulating spindle angle.
#[derive(Debug)]
pub struct TurningThreading {
    spindle_axis: String,
    ordering: Vec<String>,
    synchronized: bool,
    turning_tool: bool,
    /// Last axis values seen.
    pub last_axis_values: Vec<f64>,
}

impl TurningThreading {
    /// A stage for the named turning spindle axis.
    #[must_use]
    pub fn new(spindle_axis: &str) -> Self {
        TurningThreading {
            spindle_axis: spindle_axis.to_string(),
            ordering: Vec::new(),
            synchronized: false,
            turning_tool: false,
            last_axis_values: Vec::new(),
        }
    }
}

impl Stage for TurningThreading {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        match ev {
            Event::Record(Record::AxisOrdering(ref list)) => {
                self.ordering = list.iter().map(|(n, _)| n.clone()).collect();
                out.push(ev);
            }
            Event::Record(Record::Command(12)) => {
                self.synchronized = true;
                out.push(ev);
            }
            Event::Record(Record::Command(13)) => {
                self.synchronized = false;
                out.push(ev);
            }
            Event::ToolChange(_, turning) => {
                self.turning_tool = turning;
                out.push(ev);
            }
            Event::Record(Record::AxisValues(mut v)) => {
                if self.synchronized && self.turning_tool {
                    if let Some(i) = self.ordering.iter().position(|n| *n == self.spindle_axis) {
                        if let Some(x) = v.get_mut(i) {
                            *x = 0.0;
                        }
                    }
                }
                self.last_axis_values = v.clone();
                out.push(Event::Record(Record::AxisValues(v)));
            }
            other => out.push(other),
        }
    }
}

/// Emits a `LOAD_TOOL` command at the first operation section after each tool change.
#[derive(Debug, Default)]
pub struct NcToolInsertion {
    pending_tool: bool,
}

impl Stage for NcToolInsertion {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        match &ev {
            Event::ToolChange(..) => self.pending_tool = true,
            Event::Record(Record::Section(SectionType::Operation)) if self.pending_tool => {
                self.pending_tool = false;
                out.push(ev);
                out.push(Event::Record(Record::Command(9)));
                return;
            }
            _ => {}
        }
        out.push(ev);
    }
}

/// Solves each Cartesian motion into machine axis values (an `AxisOrdering` once, then
/// `AxisValues` before each motion), reporting solve failures (code 8) and a retract to limit
/// on a machine without linear limits (code 23), and collecting overtravel separately. The
/// rotary values are the ones the post supplied in its last `AxisValues` record, or the
/// current pose.
#[derive(Debug)]
pub struct SolverStage {
    solver: MachineSolver,
    ordering_sent: bool,
    rotary: Vec<f64>,
    /// The tool reference frame (set by a `ToolReference` frame based on `ToolCS`); its origin
    /// is the solved tool tip.
    pub tool_reference: Option<super::Frame>,
    /// Overtravel of the solved poses, in stream order.
    pub overtravels: Vec<crate::machine::overtravel::Violation>,
}

impl SolverStage {
    /// A stage for a solver.
    #[must_use]
    pub fn new(solver: MachineSolver) -> Self {
        let rotary = vec![0.0; solver.rotary_count()];
        SolverStage {
            solver,
            ordering_sent: false,
            rotary,
            tool_reference: None,
            overtravels: Vec::new(),
        }
    }
}

impl Stage for SolverStage {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        match &ev {
            Event::Record(Record::TaggedFrame { tag, base, frame }) => {
                if tag == "ToolReference" && base == "ToolCS" {
                    self.tool_reference = Some(*frame);
                    self.solver.set_tool_tip(frame.origin);
                }
            }
            Event::RetractAlongToolAxisToLimit => {
                if self
                    .solver
                    .limits()
                    .iter()
                    .take(3)
                    .all(|l| l.range.is_non_range())
                {
                    out.push(issue(
                        ISSUE_RETRACT_WITHOUT_LIMITS,
                        "retracting to the machine limit needs limits on every linear axis; add them to the machine or change the post",
                    ));
                }
            }
            Event::Record(Record::AxisValues(v)) => {
                // Post-supplied values: their rotary part drives the next solves.
                let n = self.rotary.len();
                if v.len() >= n {
                    self.rotary.copy_from_slice(&v[v.len() - n..]);
                }
            }
            Event::Record(r) => {
                if let (Some(target), Some(_)) = (target_of(r), motion_direction(r)) {
                    if !self.ordering_sent {
                        self.ordering_sent = true;
                        out.push(Event::Record(Record::AxisOrdering(
                            self.solver.axis_ordering(),
                        )));
                    }
                    match self.solver.solve(target, &self.rotary) {
                        Ok(pose) => {
                            self.overtravels.extend(pose.violations);
                            out.push(Event::Record(Record::AxisValues(pose.values)));
                        }
                        Err(e) => out.push(issue(ISSUE_SOLVE_FAILED, &e.to_string())),
                    }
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

/// One recorded machine motion.
#[derive(Clone, Debug, PartialEq)]
pub struct MachineMotion {
    /// Operation id.
    pub operation_id: Option<i32>,
    /// Section index within the stream.
    pub section: usize,
    /// Pattern instance.
    pub pattern_instance: Option<i32>,
    /// Target position.
    pub target: [f64; 3],
    /// Machine axis values (when solved).
    pub axis_values: Vec<f64>,
    /// Feed (`None` for rapids).
    pub feed: Option<f64>,
}

/// Records motions per operation, section and pattern instance.
#[derive(Debug, Default)]
pub struct MachineMotionRecorder {
    operation_id: Option<i32>,
    section: usize,
    pattern_instance: Option<i32>,
    axis_values: Vec<f64>,
    /// Recorded motions.
    pub motions: Vec<MachineMotion>,
}

impl MachineMotionRecorder {
    /// Motions of one operation.
    #[must_use]
    pub fn motion_range(&self, operation_id: i32) -> Vec<&MachineMotion> {
        self.motions
            .iter()
            .filter(|m| m.operation_id == Some(operation_id))
            .collect()
    }
}

impl Stage for MachineMotionRecorder {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        if let Event::Record(r) = &ev {
            match r {
                Record::OperationId(id) => self.operation_id = Some(*id),
                Record::Section(_) => self.section += 1,
                Record::PatternChildInstance(i) => self.pattern_instance = Some(*i),
                Record::PatternClose(_) => self.pattern_instance = None,
                Record::AxisValues(v) => self.axis_values = v.clone(),
                _ => {
                    if let Some(target) = target_of(r) {
                        let feed = match r {
                            Record::Linear { feed, .. }
                            | Record::Linear5D { feed, .. }
                            | Record::Helical { feed, .. } => Some(*feed),
                            _ => None,
                        };
                        self.motions.push(MachineMotion {
                            operation_id: self.operation_id,
                            section: self.section,
                            pattern_instance: self.pattern_instance,
                            target,
                            axis_values: std::mem::take(&mut self.axis_values),
                            feed,
                        });
                    }
                }
            }
        }
        out.push(ev);
    }
}

/// A collected issue.
#[derive(Clone, Debug, PartialEq)]
pub struct CollectedIssue {
    /// Code.
    pub code: i32,
    /// Text.
    pub text: String,
    /// Severity (2 warning, 3 error).
    pub severity: u8,
    /// Operation id at the time.
    pub operation_id: Option<i32>,
}

/// Collects issues.
#[derive(Debug, Default)]
pub struct IssueChecking {
    operation_id: Option<i32>,
    /// Issues in order.
    pub issues: Vec<CollectedIssue>,
}

impl IssueChecking {
    /// Error-severity issues.
    #[must_use]
    pub fn simulation_error_range(&self) -> Vec<&CollectedIssue> {
        self.issues.iter().filter(|i| i.severity == 3).collect()
    }
}

impl Stage for IssueChecking {
    fn process(&mut self, ev: Event, out: &mut Vec<Event>) {
        match &ev {
            Event::Record(Record::OperationId(id)) => self.operation_id = Some(*id),
            Event::Record(Record::Issue { code, text }) => self.issues.push(CollectedIssue {
                code: *code,
                text: text.clone(),
                severity: severity_of_issue(*code),
                operation_id: self.operation_id,
            }),
            _ => {}
        }
        out.push(ev);
    }
}

/// The assembled chain; its output is the stream records for the writer.
#[derive(Debug)]
pub struct ProcessingChain {
    /// Mode checks.
    pub catch_errors: CatchErrors,
    /// Controller state.
    pub controller: ControllerState,
    /// Radius compensation.
    pub compensation: RadiusCompensation,
    /// Turning threads.
    pub threading: TurningThreading,
    /// Tool insertion.
    pub tool_insertion: NcToolInsertion,
    /// Solver (absent when no machine is known).
    pub solver: Option<SolverStage>,
    /// Motion recorder.
    pub motions: MachineMotionRecorder,
    /// Issue collector.
    pub issues: IssueChecking,
    output: Vec<Record>,
}

impl ProcessingChain {
    /// A chain with an optional solver; `turning_spindle` names the axis reset by threading.
    #[must_use]
    pub fn new(solver: Option<MachineSolver>, turning_spindle: &str) -> Self {
        ProcessingChain {
            catch_errors: CatchErrors::default(),
            controller: ControllerState::default(),
            compensation: RadiusCompensation::default(),
            threading: TurningThreading::new(turning_spindle),
            tool_insertion: NcToolInsertion::default(),
            solver: solver.map(SolverStage::new),
            motions: MachineMotionRecorder::default(),
            issues: IssueChecking::default(),
            output: Vec::new(),
        }
    }

    fn stages(&mut self) -> Vec<&mut dyn Stage> {
        let mut v: Vec<&mut dyn Stage> = vec![
            &mut self.catch_errors,
            &mut self.controller,
            &mut self.compensation,
            &mut self.threading,
            &mut self.tool_insertion,
        ];
        if let Some(s) = self.solver.as_mut() {
            v.push(s);
        }
        v.push(&mut self.motions);
        v.push(&mut self.issues);
        v
    }

    fn run(&mut self, mut events: Vec<Event>, flush: bool) {
        for stage in self.stages() {
            let mut next = Vec::new();
            for ev in events {
                stage.process(ev, &mut next);
            }
            if flush {
                stage.finish(&mut next);
            }
            events = next;
        }
        for ev in events {
            if let Event::Record(r) = ev {
                self.output.push(r);
            }
        }
    }

    /// Feeds one event.
    pub fn push(&mut self, ev: Event) {
        self.run(vec![ev], false);
    }

    /// Flushes every stage and returns the records for the writer.
    pub fn finish(&mut self) -> Vec<Record> {
        // Flush stage by stage so buffered events still pass the later stages.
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
            for ev in events {
                if let Event::Record(r) = ev {
                    self.output.push(r);
                }
            }
        }
        std::mem::take(&mut self.output)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::{Axis, MachineConfiguration, Range, range::Actuator};

    fn lin(x: f64, y: f64) -> Event {
        Event::Record(Record::Linear {
            target: [x, y, 0.0],
            feed: 100.0,
            flags: 0,
        })
    }

    #[test]
    fn tilted_plane_with_tcp_is_an_error() {
        let mut c = ProcessingChain::new(None, "C");
        c.push(Event::TcpMode(true));
        c.push(Event::TiltedWorkPlane(TiltedWorkPlane::ByEulerAngles(
            [0.0; 3],
        )));
        let out = c.finish();
        assert_eq!(c.issues.simulation_error_range().len(), 1);
        assert!(matches!(out[0], Record::Issue { code: 14, .. }));
        assert_eq!(c.controller.tilted_work_plane, TiltedWorkPlane::Off);
    }

    #[test]
    fn mode_changes_under_compensation_have_their_own_codes() {
        let mut c = ProcessingChain::new(None, "C");
        c.push(Event::Compensation(Compensation::Left, 1.0));
        c.push(Event::TcpMode(false));
        c.push(Event::TiltedWorkPlane(TiltedWorkPlane::ByAlignToPose));
        let codes: Vec<i32> = c
            .finish()
            .iter()
            .filter_map(|r| match r {
                Record::Issue { code, .. } => Some(*code),
                _ => None,
            })
            .collect();
        assert_eq!(
            codes,
            vec![ISSUE_TCP_DURING_COMPENSATION, ISSUE_TWP_DURING_COMPENSATION]
        );
    }

    #[test]
    fn radius_compensation_offsets_and_joins_corners() {
        let mut c = ProcessingChain::new(None, "C");
        c.push(lin(0.0, 0.0));
        c.push(Event::Compensation(Compensation::Left, 1.0));
        c.push(lin(10.0, 0.0));
        c.push(lin(10.0, 10.0));
        c.push(Event::TcpMode(true));
        let out = c.finish();
        let targets: Vec<[f64; 3]> = out.iter().filter_map(target_of).collect();
        assert_eq!(targets[0], [0.0, 0.0, 0.0]);
        // Corner of the two offset lines (y = 1 and x = 9).
        assert!((targets[1][0] - 9.0).abs() < 1e-12 && (targets[1][1] - 1.0).abs() < 1e-12);
        assert_eq!(targets[2], [9.0, 10.0, 0.0]);
        assert_eq!(c.issues.issues.len(), 1);
    }

    #[test]
    fn threading_zeroes_the_spindle_axis() {
        let mut c = ProcessingChain::new(None, "C");
        c.push(Event::ToolChange(1, true));
        c.push(Event::Record(Record::AxisOrdering(vec![
            ("X".into(), String::new()),
            ("C".into(), String::new()),
        ])));
        c.push(Event::Record(Record::Command(12)));
        c.push(Event::Record(Record::AxisValues(vec![1.0, 7.0])));
        c.push(Event::Record(Record::Command(13)));
        c.push(Event::Record(Record::AxisValues(vec![1.0, 7.0])));
        let out = c.finish();
        let values: Vec<&Vec<f64>> = out
            .iter()
            .filter_map(|r| match r {
                Record::AxisValues(v) => Some(v),
                _ => None,
            })
            .collect();
        assert_eq!(values, vec![&vec![1.0, 0.0], &vec![1.0, 7.0]]);
    }

    #[test]
    fn solver_stage_emits_axis_values_and_issues() {
        let mut m = MachineConfiguration::empty();
        for c in 0..3 {
            let mut v = [0.0; 3];
            v[c as usize] = 1.0;
            m.add_axis(Axis::linear(
                c,
                v,
                Some(Range::new(-50.0, 50.0, Actuator::Linear)),
            ))
            .unwrap();
        }
        let solver = MachineSolver::new(&m).unwrap();
        let mut c = ProcessingChain::new(Some(solver), "C");
        c.push(Event::ToolChange(3, false));
        c.push(Event::Record(Record::OperationId(7)));
        c.push(Event::Record(Record::Section(SectionType::Operation)));
        c.push(Event::Record(Record::Rapid {
            target: [1.0, 2.0, 3.0],
            flags: 0,
        }));
        c.push(lin(80.0, 0.0));
        c.push(Event::RetractAlongToolAxisToLimit);
        let out = c.finish();
        assert!(out.contains(&Record::Command(9)));
        assert!(
            out.iter()
                .any(|r| matches!(r, Record::AxisOrdering(l) if l.len() == 3))
        );
        assert!(out.contains(&Record::AxisValues(vec![1.0, 2.0, 3.0])));
        // Overtravel is collected by the solver stage, not reported as an issue.
        assert!(c.issues.simulation_error_range().is_empty());
        assert_eq!(c.solver.as_ref().unwrap().overtravels.len(), 1);
        let motions = c.motions.motion_range(7);
        assert_eq!(motions.len(), 2);
        assert_eq!(motions[0].axis_values, vec![1.0, 2.0, 3.0]);
        assert_eq!(motions[1].feed, Some(100.0));
        // Without linear limits a retract to the limit is reported with code 23.
        let mut free = MachineConfiguration::default();
        free.add_axis(Axis::rotary(true, [0.0, 0.0, 1.0], 2, None))
            .unwrap();
        let mut c = ProcessingChain::new(Some(MachineSolver::new(&free).unwrap()), "C");
        c.push(Event::RetractAlongToolAxisToLimit);
        assert!(matches!(c.finish()[0], Record::Issue { code: 23, .. }));
    }
}
