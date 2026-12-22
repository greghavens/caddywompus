//! Canned hole cycles: the cycle record and its expansion into explicit moves.
//!
//! A cycle record holds one kind, a set of named values (clearance, retract, stock, depth, feed,
//! dwell, pecks, shift and so on) and the hole points. Expansion turns every hole into rapids,
//! feed moves, spindle commands and dwells, the way the NC library does it; the record writer
//! ([`write_record`]) produces the record the way the original writers do, including their
//! quirks (stock written with the retract value, chip breaking without its accumulation depth,
//! fine boring without its shift angle).
//!
//! Heights are coordinates along the spindle axis; all lengths are in the record's unit.

use super::movement;

/// Tolerance used throughout the cycle code.
pub const TOLERANCE: f64 = 1e-9;
/// Flag bit on the re-approach move before every peck after the first.
pub const FLAG_REAPPROACH: u32 = 0x0800_0000;
/// Per-point flag: finish at the height held before the cycle instead of clearance.
pub const FLAG_RETURN_TO_INITIAL: u32 = 0x1000_0000;
/// Low flag bit of a cycle feed move entering material.
pub const FLAG_ENTER: u32 = 1;
/// Low flag bit of a cycle feed move about to leave material.
pub const FLAG_LEAVE: u32 = 2;
/// Most levels of a circular pocket.
pub const MAX_POCKET_LEVELS: usize = 100_000;
/// Most helix revolutions.
pub const MAX_REVOLUTIONS: f64 = 1000.0;
/// Largest sweep emitted as one helix arc (about 355 degrees).
pub const SINGLE_ARC_SWEEP: f64 = 6.195_918_844_579_87;
/// Sweep of one helix piece when split (270 degrees).
pub const SPLIT_SWEEP: f64 = 4.712_388_980_384_69;
/// Flag bit on an intermediate piece of a split arc.
pub const FLAG_PIECE: u32 = 8;
/// Left radius compensation flag.
pub const FLAG_COMP_LEFT: u32 = 0x80;
/// Right radius compensation flag.
pub const FLAG_COMP_RIGHT: u32 = 0x100;
/// Most peck passes for one hole.
pub const MAX_PECKS: usize = 100_000;

/// Command codes the expansion emits.
pub mod command {
    /// Spindle clockwise.
    pub const SPINDLE_CW: i32 = 4;
    /// Spindle counter-clockwise.
    pub const SPINDLE_CCW: i32 = 5;
    /// Start spindle.
    pub const START_SPINDLE: i32 = 6;
    /// Stop spindle.
    pub const STOP_SPINDLE: i32 = 7;
    /// Orient spindle.
    pub const ORIENT_SPINDLE: i32 = 8;
    /// Activate speed-feed synchronisation.
    pub const SYNC_ON: i32 = 12;
    /// Deactivate speed-feed synchronisation.
    pub const SYNC_OFF: i32 = 13;
}

/// Cycle kind numbers.
pub mod kind {
    /// Drilling.
    pub const DRILLING: u32 = 1;
    /// Counterboring.
    pub const COUNTERBORING: u32 = 2;
    /// Chip breaking.
    pub const CHIP_BREAKING: u32 = 3;
    /// Deep drilling.
    pub const DEEP_DRILLING: u32 = 4;
    /// Break-through drilling.
    pub const BREAK_THROUGH_DRILLING: u32 = 5;
    /// Gun drilling.
    pub const GUN_DRILLING: u32 = 6;
    /// Tapping (hand from the tool).
    pub const TAPPING: u32 = 7;
    /// Left tapping.
    pub const LEFT_TAPPING: u32 = 8;
    /// Right tapping.
    pub const RIGHT_TAPPING: u32 = 9;
    /// Tapping with chip breaking (hand from the tool).
    pub const TAPPING_WITH_CHIP_BREAKING: u32 = 10;
    /// Left tapping with chip breaking.
    pub const LEFT_TAPPING_WITH_CHIP_BREAKING: u32 = 11;
    /// Right tapping with chip breaking.
    pub const RIGHT_TAPPING_WITH_CHIP_BREAKING: u32 = 12;
    /// Reaming.
    pub const REAMING: u32 = 13;
    /// Boring.
    pub const BORING: u32 = 14;
    /// Stop boring.
    pub const STOP_BORING: u32 = 15;
    /// Fine boring.
    pub const FINE_BORING: u32 = 16;
    /// Back boring.
    pub const BACK_BORING: u32 = 17;
    /// Circular pocket milling.
    pub const CIRCULAR_POCKET_MILLING: u32 = 18;
    /// Rectangular pocket milling.
    pub const RECTANGULAR_POCKET_MILLING: u32 = 19;
    /// Slot milling.
    pub const SLOT_MILLING: u32 = 20;
    /// Circular slot milling.
    pub const CIRCULAR_SLOT_MILLING: u32 = 21;
    /// Bore milling.
    pub const BORE_MILLING: u32 = 22;
    /// Thread milling (generic or right hand).
    pub const THREAD_MILLING: u32 = 23;
    /// Left thread milling.
    pub const LEFT_THREAD_MILLING: u32 = 24;
    /// Custom.
    pub const CUSTOM: u32 = 25;
    /// Probe.
    pub const PROBE: u32 = 26;
    /// The probing kind that expands as drilling (circular hole probing).
    pub const PROBING_CIRCULAR_HOLE: u32 = 42;
    /// Inspection.
    pub const INSPECTION: u32 = 63;
    /// Thread turning.
    pub const THREAD_TURNING: u32 = 64;
}

/// Unit of the record (fixes the default safe distance).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CycleUnit {
    /// Millimetres (the default).
    #[default]
    Millimeters,
    /// Inches.
    Inches,
}

impl CycleUnit {
    /// The default safe and chip-break distance: 0.125 mm or 0.005 in.
    #[must_use]
    pub fn safe_distance(self) -> f64 {
        match self {
            CycleUnit::Millimeters => 0.125,
            CycleUnit::Inches => 0.005,
        }
    }
}

/// The values of a cycle record. Absent heights take the record defaults (see [`Cycle::new`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CycleParameters {
    /// Kind number.
    pub kind: u32,
    /// Clearance height.
    pub clearance: Option<f64>,
    /// Retract height.
    pub retract: Option<f64>,
    /// Stock (top of hole) height.
    pub stock: Option<f64>,
    /// Depth below stock.
    pub depth: f64,
    /// Feed rate of every feed move.
    pub feed: f64,
    /// Dwell at the bottom (seconds).
    pub dwell: f64,
    /// Dwell after every chip-break back-off (seconds).
    pub dwell_after_back_off: f64,
    /// Lateral shift distance (fine and back boring).
    pub shift: f64,
    /// Lateral shift orientation (radians).
    pub shift_orientation: f64,
    /// First peck.
    pub first_peck: f64,
    /// Peck reduction.
    pub peck_reduction: f64,
    /// Minimum peck.
    pub minimum_peck: f64,
    /// Depth cut between full retracts (chip breaking).
    pub accumulated_depth: f64,
    /// Chip-break back-off distance; negative uses the safe distance.
    pub back_off: f64,
    /// Back-bore distance.
    pub back_bore_distance: f64,
    /// Right-hand thread (kinds 7 and 10 take it from the tool).
    pub right_hand: bool,
    /// Hole or pocket diameter (milling cycles).
    pub diameter: f64,
    /// Thread or helix pitch.
    pub pitch: f64,
    /// Stepover.
    pub stepover: f64,
    /// Number of steps (bore and thread milling); negative fails.
    pub steps: i32,
    /// Plunge feed (circular pocket only).
    pub plunge_feed: f64,
    /// Incremental depth per level (circular pocket).
    pub incremental_depth: f64,
    /// Conventional milling (climb otherwise).
    pub conventional: bool,
    /// Compensation: 0 computer, 1 control, 2 wear, 3 inverse wear.
    pub compensation: u32,
    /// Repeat the finishing pass.
    pub repeat: bool,
    /// Cutting diameter of the tool (a form mill's stored diameter, else twice the largest
    /// profile radius).
    pub tool_diameter: f64,
    /// Incremental X (thread turning).
    pub incremental_x: f64,
    /// Incremental Z (thread turning).
    pub incremental_z: f64,
}

/// One hole point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CyclePoint {
    /// Position.
    pub position: [f64; 3],
    /// Tool axis, when the point carries one (makes the whole record tilted).
    pub axis: Option<[f64; 3]>,
    /// Per-point flag word.
    pub flags: u32,
}

/// One output item of the expansion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CycleOutput {
    /// Rapid move.
    Rapid {
        /// End point.
        target: [f64; 3],
        /// Flag word.
        flags: u32,
    },
    /// Rapid move with a tool axis (tilted records).
    RapidWithAxis {
        /// End point.
        target: [f64; 3],
        /// Tool axis.
        axis: [f64; 3],
    },
    /// Feed move.
    Linear {
        /// End point.
        target: [f64; 3],
        /// Feed rate.
        feed: f64,
        /// Flag word.
        flags: u32,
    },
    /// Counter-clockwise arc about `normal` (clockwise only for helix pieces of a negative
    /// sweep), or a full circle ending where it starts.
    Arc {
        /// Centre.
        center: [f64; 3],
        /// End point.
        end: [f64; 3],
        /// Normal.
        normal: [f64; 3],
        /// Feed rate.
        feed: f64,
        /// Flag word.
        flags: u32,
        /// Full circle.
        full: bool,
        /// Clockwise.
        clockwise: bool,
    },
    /// One native helical record (big sweeps allowed).
    Helix {
        /// Centre (the axis point at the end height).
        center: [f64; 3],
        /// End point.
        end: [f64; 3],
        /// Normal.
        normal: [f64; 3],
        /// Sweep (radians).
        sweep: f64,
        /// Feed rate.
        feed: f64,
        /// Flag word.
        flags: u32,
    },
    /// An NC command (see [`command`]).
    Command(i32),
    /// Dwell (seconds).
    Dwell(f64),
    /// Open the expanded group of a hole, named by the kind number.
    GroupOpen(u32),
    /// Close the group.
    GroupClose,
}

/// Failure of an expansion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CycleError {
    /// The kind is not a hole cycle, is 0 or unknown.
    NotAHoleCycle(u32),
    /// A peck shrank to zero or below.
    PeckNotPositive,
    /// More than [`MAX_PECKS`] passes.
    TooManyPecks,
    /// A milling cycle reported a numeric failure code: 1 turning mode, 2 pitch not positive,
    /// 3 stepover not positive, 4 bad incremental depth, 5 pocket diameter not positive, 7 too
    /// many revolutions.
    Code(u32),
    /// A milling cycle failed without a code (bad diameter schedule, negative step count, no
    /// thread radius, too many pocket levels, unknown compensation).
    Failed,
}

impl std::fmt::Display for CycleError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            CycleError::NotAHoleCycle(k) => write!(f, "cycle kind {k} cannot be expanded"),
            CycleError::PeckNotPositive => write!(f, "the peck depth is no longer positive"),
            CycleError::TooManyPecks => write!(f, "the peck count exceeds its limit"),
            CycleError::Code(c) => write!(f, "the milling cycle failed with code {c}"),
            CycleError::Failed => write!(f, "the milling cycle could not be expanded"),
        }
    }
}

impl std::error::Error for CycleError {}

/// The packed flag word of a movement number.
#[must_use]
pub const fn movement_flags(m: u32) -> u32 {
    ((m & 0xF) << 16) | ((m >> 2) & 4)
}

const CUTTING: u32 = movement_flags(movement::CUTTING);
const LEAD_OUT: u32 = movement_flags(movement::LEAD_OUT);
const PLUNGE: u32 = movement_flags(movement::PLUNGE);

const BIT_FEED_OUT: u32 = 1;
const BIT_SPINDLE_STOP: u32 = 2;
const BIT_ORIENT_SHIFT: u32 = 4;
const BIT_SYNC: u32 = 8;
const BIT_LEFT: u32 = 0x10;
const BIT_RIGHT: u32 = 0x20;

fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale3(a: [f64; 3], k: f64) -> [f64; 3] {
    [a[0] * k, a[1] * k, a[2] * k]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

/// Rotates `v` about the unit axis `n` by `angle` (right-handed).
fn rotate3(v: [f64; 3], n: [f64; 3], angle: f64) -> [f64; 3] {
    let (s, c) = angle.sin_cos();
    let k = dot3(n, v) * (1.0 - c);
    add3(add3(scale3(v, c), scale3(cross3(n, v), s)), scale3(n, k))
}

/// Adds a world X/Y offset of radius `r` at `angle`.
fn polar_xy(p: [f64; 3], r: f64, angle: f64) -> [f64; 3] {
    let (s, c) = angle.sin_cos();
    [p[0] + r * c, p[1] + r * s, p[2]]
}

/// Effect of the compensation mode on a bore or thread pass: the flag and whether the tool
/// diameter is taken off the path diameter.
fn compensation(mode: u32, conventional: bool, force_computer: bool) -> Option<(u32, bool)> {
    let (climb_flag, conv_flag) = (FLAG_COMP_LEFT, FLAG_COMP_RIGHT);
    let pick = |a: u32, b: u32| if conventional { b } else { a };
    match if force_computer { 0 } else { mode } {
        0 => Some((0, true)),
        1 => Some((pick(climb_flag, conv_flag), false)),
        2 => Some((pick(climb_flag, conv_flag), true)),
        3 => Some((pick(conv_flag, climb_flag), true)),
        _ => None,
    }
}

/// A cycle record with its normalised heights, ready to expand.
#[derive(Clone, Debug, PartialEq)]
pub struct Cycle {
    /// Values as given.
    pub parameters: CycleParameters,
    /// Effective clearance: max(clearance, effective retract).
    pub clearance: f64,
    /// Effective retract: max(retract, stock).
    pub retract: f64,
    /// Stock height.
    pub stock: f64,
    /// Hole points.
    pub points: Vec<CyclePoint>,
    /// Spindle axis index for non-tilted records (0 X, 1 Y, 2 Z).
    pub spindle_index: usize,
    /// Turning mode: X is the height and points lie at (height, Y, 0).
    pub turning: bool,
    /// Record unit.
    pub unit: CycleUnit,
    /// Open a group per hole.
    pub grouping: bool,
    /// Emit helices as one native record instead of arc pieces.
    pub allow_big_sweeps: bool,
    /// Treat every compensation mode as computer compensation.
    pub force_computer_compensation: bool,
}

impl Cycle {
    /// Normalises the heights: missing clearance is 0, missing retract is the clearance,
    /// missing stock is the retract; then retract = max(retract, stock) and clearance =
    /// max(clearance, retract).
    #[must_use]
    pub fn new(parameters: CycleParameters, points: Vec<CyclePoint>) -> Cycle {
        let clearance = parameters.clearance.unwrap_or(0.0);
        let retract = parameters.retract.unwrap_or(clearance);
        let stock = parameters.stock.unwrap_or(retract);
        let retract = retract.max(stock);
        let clearance = clearance.max(retract);
        Cycle {
            parameters,
            clearance,
            retract,
            stock,
            points,
            spindle_index: 2,
            turning: false,
            unit: CycleUnit::default(),
            grouping: false,
            allow_big_sweeps: false,
            force_computer_compensation: false,
        }
    }

    /// The bottom of every hole: stock − depth.
    #[must_use]
    pub fn bottom(&self) -> f64 {
        self.stock - self.parameters.depth
    }

    fn tilted(&self) -> bool {
        self.points.iter().any(|p| p.axis.is_some())
    }
}

/// The expansion state: the current position and the output.
#[derive(Debug, Default)]
pub struct Expander {
    /// Current position (`None` until known).
    pub current: Option<[f64; 3]>,
    /// Output so far.
    pub output: Vec<CycleOutput>,
}

struct Hole<'a> {
    cycle: &'a Cycle,
    point: [f64; 3],
    axis: Option<[f64; 3]>,
    flags: u32,
}

impl Hole<'_> {
    fn index(&self) -> usize {
        if self.cycle.turning {
            0
        } else {
            self.cycle.spindle_index
        }
    }

    /// The point at height `h` (for this hole, or for any position `p`).
    fn at_of(&self, p: [f64; 3], h: f64) -> [f64; 3] {
        if let Some(a) = self.axis {
            let d = a[0] * p[0] + a[1] * p[1] + a[2] * p[2] + h;
            return [p[0] + d * a[0], p[1] + d * a[1], p[2] + d * a[2]];
        }
        let mut q = p;
        q[self.index()] = h;
        if self.cycle.turning {
            q[2] = 0.0;
        }
        q
    }

    fn at(&self, h: f64) -> [f64; 3] {
        self.at_of(self.point, h)
    }

    fn height(&self, p: [f64; 3]) -> f64 {
        match self.axis {
            Some(a) => a[0] * p[0] + a[1] * p[1] + a[2] * p[2],
            None => p[self.index()],
        }
    }
}

impl Expander {
    /// A fresh expander at an unknown position.
    #[must_use]
    pub fn new() -> Self {
        Expander::default()
    }

    fn rapid(&mut self, target: [f64; 3], flags: u32) {
        if flags == 0 && self.current == Some(target) {
            return;
        }
        self.output.push(CycleOutput::Rapid { target, flags });
        self.current = Some(target);
    }

    fn rapid_always(&mut self, target: [f64; 3]) {
        self.output.push(CycleOutput::Rapid { target, flags: 0 });
        self.current = Some(target);
    }

    fn feed(&mut self, target: [f64; 3], feed: f64, flags: u32) {
        self.output.push(CycleOutput::Linear {
            target,
            feed,
            flags,
        });
        self.current = Some(target);
    }

    fn command(&mut self, c: i32) {
        self.output.push(CycleOutput::Command(c));
    }

    /// Moves to the hole at clearance without touching the current position.
    fn preliminary(&mut self, h: &Hole<'_>) {
        if let Some(a) = h.axis {
            self.output.push(CycleOutput::RapidWithAxis {
                target: h.point,
                axis: a,
            });
            return;
        }
        let c = h.cycle.clearance;
        if let Some(cur) = self.current {
            let z = h.height(cur);
            if z > c {
                self.output.push(CycleOutput::Rapid {
                    target: h.at(z),
                    flags: 0,
                });
            } else if z < c {
                self.output.push(CycleOutput::Rapid {
                    target: h.at_of(cur, c),
                    flags: 0,
                });
            }
        }
        self.output.push(CycleOutput::Rapid {
            target: h.at(c),
            flags: 0,
        });
    }

    /// The height a hole finishes at: clearance, or the height before the cycle under
    /// [`FLAG_RETURN_TO_INITIAL`] (not in tilted records).
    fn final_height(&self, h: &Hole<'_>, initial: Option<f64>) -> f64 {
        match initial {
            Some(z) if h.flags & FLAG_RETURN_TO_INITIAL != 0 && h.axis.is_none() => z,
            _ => h.cycle.clearance,
        }
    }

    fn open(&mut self, h: &Hole<'_>, group: u32) {
        if h.cycle.grouping {
            self.output.push(CycleOutput::GroupOpen(group));
        }
    }

    fn close(&mut self, h: &Hole<'_>) {
        if h.cycle.grouping {
            self.output.push(CycleOutput::GroupClose);
        }
    }

    fn shifted(h: &Hole<'_>) -> [f64; 3] {
        let p = &h.cycle.parameters;
        let (s, c) = p.shift_orientation.sin_cos();
        let (u, v) = match h.index() {
            0 => (1, 2),
            1 => (0, 2),
            _ => (0, 1),
        };
        let mut q = h.point;
        q[u] += p.shift * c;
        q[v] += p.shift * s;
        q
    }

    fn single(&mut self, h: &Hole<'_>, bits: u32, dwell: bool, group: u32) {
        let cy = h.cycle;
        let feed = cy.parameters.feed;
        self.open(h, group);
        let initial = self.current.map(|c| h.height(c));
        self.preliminary(h);
        if cy.clearance > cy.retract {
            self.rapid(h.at(cy.retract), 0);
        }
        if bits & BIT_LEFT != 0 {
            self.command(command::SPINDLE_CCW);
        }
        if bits & BIT_RIGHT != 0 {
            self.command(command::SPINDLE_CW);
        }
        if bits & BIT_SYNC != 0 {
            self.command(command::SYNC_ON);
        }
        let feed_out = bits & (BIT_FEED_OUT | BIT_SYNC) != 0;
        let leave = if feed_out { 0 } else { FLAG_LEAVE };
        self.feed(h.at(cy.bottom()), feed, CUTTING | FLAG_ENTER | leave);
        if dwell && cy.parameters.dwell >= TOLERANCE {
            self.output.push(CycleOutput::Dwell(cy.parameters.dwell));
        }
        if bits & BIT_SPINDLE_STOP != 0 {
            self.command(command::STOP_SPINDLE);
        }
        if bits & BIT_ORIENT_SHIFT != 0 {
            self.command(command::ORIENT_SPINDLE);
            let s = Self::shifted(h);
            self.feed(h.at_of(s, cy.bottom()), feed, CUTTING);
        }
        if bits & BIT_SPINDLE_STOP == 0 {
            if bits & BIT_LEFT != 0 {
                self.command(command::SPINDLE_CW);
            }
            if bits & BIT_RIGHT != 0 {
                self.command(command::SPINDLE_CCW);
            }
        }
        let cur = self.current.unwrap_or(h.point);
        if feed_out {
            self.feed(h.at_of(cur, cy.retract), feed, LEAD_OUT | FLAG_LEAVE);
        } else {
            self.rapid(h.at_of(cur, cy.clearance), 0);
        }
        if bits & BIT_ORIENT_SHIFT != 0 {
            self.rapid(h.at(cy.clearance), 0);
        }
        if bits & BIT_SYNC != 0 {
            self.command(command::SYNC_OFF);
        }
        if bits & BIT_SPINDLE_STOP != 0 {
            self.command(command::START_SPINDLE);
        }
        let cur = self.current.unwrap_or(h.point);
        let z = self.final_height(h, initial);
        self.rapid_always(h.at_of(cur, z));
        self.close(h);
    }

    fn peck(
        &mut self,
        h: &Hole<'_>,
        bits: u32,
        accumulated: f64,
        back_off: f64,
        dwell_after: f64,
        group: u32,
    ) -> Result<(), CycleError> {
        let cy = h.cycle;
        let p = &cy.parameters;
        if p.first_peck < TOLERANCE {
            return Ok(());
        }
        let reduction = if p.peck_reduction < TOLERANCE {
            0.0
        } else {
            p.peck_reduction
        };
        let minimum = if p.minimum_peck < TOLERANCE {
            p.first_peck * 0.01
        } else {
            p.minimum_peck
        };
        let feed = p.feed;
        let sync = bits & BIT_SYNC != 0;
        let safe = cy.unit.safe_distance();
        self.open(h, group);
        let initial = self.current.map(|c| h.height(c));
        self.preliminary(h);
        if cy.turning {
            self.feed(h.at(cy.bottom()), feed, CUTTING | FLAG_ENTER | FLAG_LEAVE);
            if p.dwell >= TOLERANCE {
                self.output.push(CycleOutput::Dwell(p.dwell));
            }
            self.rapid(h.at(cy.clearance), 0);
            self.close(h);
            return Ok(());
        }
        if cy.clearance > cy.retract {
            self.rapid(h.at(cy.retract), 0);
        }
        if sync {
            self.command(command::SYNC_ON);
        }
        let bottom = cy.bottom();
        let mut level = cy.stock;
        let mut last_full = cy.stock;
        let mut peck = p.first_peck;
        let mut passes = 0;
        loop {
            passes += 1;
            if passes > MAX_PECKS {
                return Err(CycleError::TooManyPecks);
            }
            let mut target = level - peck;
            peck = (peck - reduction).max(minimum);
            if peck <= 0.0 {
                return Err(CycleError::PeckNotPositive);
            }
            if bits & BIT_LEFT != 0 {
                self.command(command::SPINDLE_CCW);
            }
            if bits & BIT_RIGHT != 0 {
                self.command(command::SPINDLE_CW);
            }
            if passes > 1 {
                let back = h.at(level + safe);
                if sync {
                    self.feed(back, feed, CUTTING | FLAG_REAPPROACH);
                } else {
                    self.rapid(back, FLAG_REAPPROACH);
                }
            }
            let last = target < bottom + TOLERANCE;
            if last {
                target = bottom;
            }
            self.feed(h.at(target), feed, CUTTING | FLAG_ENTER | FLAG_LEAVE);
            if bits & BIT_LEFT != 0 {
                self.command(command::SPINDLE_CW);
            }
            if bits & BIT_RIGHT != 0 {
                self.command(command::SPINDLE_CCW);
            }
            if last {
                break;
            }
            if last_full - target >= accumulated {
                if sync {
                    self.feed(h.at(cy.retract), feed, CUTTING);
                } else {
                    self.rapid(h.at(cy.retract), 0);
                }
                last_full = target;
            } else {
                let b = if back_off < 0.0 { safe } else { back_off };
                self.feed(h.at(target + b), feed, CUTTING);
                if dwell_after >= TOLERANCE {
                    self.output.push(CycleOutput::Dwell(dwell_after));
                }
            }
            level = target;
        }
        if p.dwell >= TOLERANCE {
            self.output.push(CycleOutput::Dwell(p.dwell));
        }
        if sync {
            let cur = self.current.unwrap_or(h.point);
            self.feed(h.at_of(cur, cy.retract), feed, CUTTING);
            self.command(command::SYNC_OFF);
        }
        let z = self.final_height(h, initial);
        if self.current.is_some_and(|c| h.height(c) < z) {
            self.rapid(h.at(z), 0);
        }
        self.close(h);
        Ok(())
    }

    fn arc(&mut self, center: [f64; 3], end: [f64; 3], normal: [f64; 3], feed: f64, flags: u32) {
        self.output.push(CycleOutput::Arc {
            center,
            end,
            normal,
            feed,
            flags,
            full: false,
            clockwise: false,
        });
        self.current = Some(end);
    }

    fn circle(&mut self, center: [f64; 3], normal: [f64; 3], feed: f64, flags: u32) {
        let end = self.current.unwrap_or(center);
        self.output.push(CycleOutput::Arc {
            center,
            end,
            normal,
            feed,
            flags,
            full: true,
            clockwise: false,
        });
        self.current = Some(end);
    }

    /// The spindle direction of a hole: its own axis, else the unit spindle axis.
    fn axis_of(h: &Hole<'_>) -> [f64; 3] {
        h.axis.unwrap_or_else(|| {
            let mut a = [0.0; 3];
            a[h.index()] = 1.0;
            a
        })
    }

    /// A helix about the line through `axis_point` along `n`, from the current position to
    /// `end`, sweeping `sweep` radians: one native record, or arc pieces of at most 270 degrees
    /// (a single arc up to about 355 degrees, its centre then at the start height).
    #[allow(clippy::too_many_arguments)]
    fn helix(
        &mut self,
        h: &Hole<'_>,
        axis_point: [f64; 3],
        end: [f64; 3],
        n: [f64; 3],
        sweep: f64,
        feed: f64,
        flags: u32,
    ) {
        let axis_at = |z: f64| h.at_of(axis_point, z);
        let he = h.height(end);
        if h.cycle.allow_big_sweeps {
            self.output.push(CycleOutput::Helix {
                center: axis_at(he),
                end,
                normal: n,
                sweep,
                feed,
                flags,
            });
            return;
        }
        let start = self.current.unwrap_or(end);
        let hs = h.height(start);
        let radial = |p: [f64; 3], z: f64| {
            let v = sub3(p, axis_at(z));
            sub3(v, scale3(n, dot3(v, n)))
        };
        let r0 = norm3(radial(start, hs));
        let e = radial(end, he);
        let r1 = norm3(e);
        let dir = if r1 > 0.0 { scale3(e, 1.0 / r1) } else { e };
        let a = sweep.abs();
        let count = if a <= SINGLE_ARC_SWEEP {
            1
        } else {
            1 + (a / SPLIT_SWEEP) as usize
        };
        let clockwise = sweep < 0.0;
        for i in 1..=count {
            let t = i as f64 / count as f64;
            let r = r0 + (r1 - r0) * t;
            let z = hs + (he - hs) * t;
            let angle = if clockwise { 1.0 } else { -1.0 } * (1.0 - t) * a;
            let p = if i == count {
                end
            } else {
                add3(axis_at(z), scale3(rotate3(dir, n, angle), r))
            };
            let center = if count == 1 { axis_at(hs) } else { axis_at(z) };
            let f = if count == 1 {
                flags
            } else if i == 1 {
                (flags & !FLAG_LEAVE) | FLAG_PIECE
            } else if i == count {
                flags & !FLAG_ENTER
            } else {
                (flags & !(FLAG_ENTER | FLAG_LEAVE)) | FLAG_PIECE
            };
            self.output.push(CycleOutput::Arc {
                center,
                end: p,
                normal: n,
                feed,
                flags: f,
                full: false,
                clockwise,
            });
            self.current = Some(p);
        }
    }

    fn milling_radius(h: &Hole<'_>, diameter: f64, subtract_tool: bool) -> f64 {
        let tool = if subtract_tool {
            h.cycle.parameters.tool_diameter
        } else {
            0.0
        };
        (diameter - tool).max(0.0) / 2.0
    }

    fn circular_pocket(&mut self, h: &Hole<'_>) -> Result<(), CycleError> {
        let cy = h.cycle;
        let p = &cy.parameters;
        let (d, inc) = (p.depth, p.incremental_depth);
        if (d == 0.0 && inc < 0.0) || (d != 0.0 && inc <= 0.0) {
            return Err(CycleError::Code(4));
        }
        if p.diameter <= 0.0 {
            return Err(CycleError::Code(5));
        }
        if p.stepover <= 0.0 {
            return Err(CycleError::Code(3));
        }
        let r = Self::milling_radius(h, p.diameter, true);
        if r <= TOLERANCE {
            let mut plain = cy.clone();
            plain.parameters.feed = p.plunge_feed;
            let hole = Hole {
                cycle: &plain,
                point: h.point,
                axis: h.axis,
                flags: 0,
            };
            self.single(&hole, 0, false, kind::DRILLING);
            return Ok(());
        }
        let sign = if p.conventional { -1.0 } else { 1.0 };
        let n = scale3(Self::axis_of(h), sign);
        self.preliminary(h);
        if cy.clearance > cy.retract {
            self.rapid(h.at(cy.retract), 0);
        }
        if cy.retract > cy.stock {
            self.feed(h.at(cy.stock), p.plunge_feed, PLUNGE);
        }
        let bottom = cy.bottom();
        let mut z = cy.stock;
        let mut levels = 0;
        loop {
            levels += 1;
            if levels > MAX_POCKET_LEVELS {
                return Err(CycleError::Failed);
            }
            z -= inc;
            let last = bottom + TOLERANCE > z;
            if last {
                z = bottom;
            }
            self.feed(h.at(z), p.plunge_feed, PLUNGE);
            self.spiral(h, h.at(z), r, n, p.repeat && last);
            self.feed(h.at(z), p.feed, CUTTING);
            if last {
                break;
            }
        }
        let cur = self.current.unwrap_or(h.point);
        self.rapid(h.at_of(cur, cy.clearance), 0);
        Ok(())
    }

    /// The pocket spiral at one level: grows from the current position by half the stepover
    /// every half turn up to the radius, then a full circle at the radius (and a second one
    /// with the repeat pass).
    fn spiral(&mut self, h: &Hole<'_>, c: [f64; 3], radius: f64, n: [f64; 3], repeat: bool) {
        let p = &h.cycle.parameters;
        let (w, feed) = (p.stepover, p.feed);
        let cur = self.current.unwrap_or(c);
        let d = norm3(sub3(cur, c));
        let u = if d > 0.0 {
            scale3(sub3(cur, c), 1.0 / d)
        } else {
            [1.0, 0.0, 0.0]
        };
        if 2.0 * radius <= 2.0 * d {
            if repeat {
                self.circle(c, n, feed, CUTTING | FLAG_LEAVE);
            }
            return;
        }
        let mut first_done = false;
        if 2.0 * d > TOLERANCE {
            self.circle(c, n, feed, CUTTING | FLAG_ENTER);
            first_done = true;
        }
        let mut i = 1;
        loop {
            let grow = (i as f64 * w + 2.0 * d) / 2.0;
            let r = grow.min(radius);
            let side = if i % 2 == 1 { 1.0 } else { -1.0 };
            let end = add3(c, scale3(u, side * r));
            let from = self.current.unwrap_or(c);
            let mid = scale3(add3(from, end), 0.5);
            let flags = if first_done {
                CUTTING
            } else {
                CUTTING | FLAG_ENTER
            };
            first_done = true;
            self.arc(mid, end, n, feed, flags);
            if grow >= radius {
                break;
            }
            i += 1;
        }
        let leave = if repeat { 0 } else { FLAG_LEAVE };
        self.circle(c, n, feed, CUTTING | leave);
        if repeat {
            self.circle(c, n, feed, CUTTING | FLAG_LEAVE);
        }
    }

    /// The diameters of the passes of a bore or thread milling cycle, smallest first.
    fn pass_diameters(h: &Hole<'_>) -> Result<Vec<f64>, CycleError> {
        let p = &h.cycle.parameters;
        if p.steps < 0 {
            return Err(CycleError::Failed);
        }
        let n = p.steps;
        if n == 0 {
            return Ok(Vec::new());
        }
        let span = 2.0 * f64::from(n - 1) * p.stepover;
        if p.diameter <= 0.0 || p.diameter - span <= 0.0 {
            return Err(CycleError::Failed);
        }
        Ok((0..n)
            .map(|k| p.diameter - 2.0 * f64::from(n - 1 - k) * p.stepover)
            .collect())
    }

    /// Sweep of a helix to the depth: depth / pitch full turns.
    fn thread_sweep(h: &Hole<'_>) -> Result<f64, CycleError> {
        let p = &h.cycle.parameters;
        if p.pitch <= 0.0 {
            return Err(CycleError::Code(2));
        }
        if h.cycle.turning {
            return Err(CycleError::Code(1));
        }
        let t = p.depth / p.pitch * std::f64::consts::TAU;
        if t > MAX_REVOLUTIONS * std::f64::consts::TAU {
            return Err(CycleError::Code(7));
        }
        Ok(t)
    }

    fn bore_mill(&mut self, h: &Hole<'_>, last_point: bool) -> Result<(), CycleError> {
        let passes = Self::pass_diameters(h)?;
        let n_pass = passes.len();
        for (k, dia) in passes.into_iter().enumerate() {
            let repeat = h.cycle.parameters.repeat && k + 1 == n_pass;
            self.bore_pass(h, dia, repeat, last_point)?;
        }
        Ok(())
    }

    fn bore_pass(
        &mut self,
        h: &Hole<'_>,
        dia: f64,
        repeat: bool,
        last_point: bool,
    ) -> Result<(), CycleError> {
        let cy = h.cycle;
        let p = &cy.parameters;
        let t = Self::thread_sweep(h)?;
        let (comp, subtract) = compensation(
            p.compensation,
            p.conventional,
            cy.force_computer_compensation,
        )
        .ok_or(CycleError::Failed)?;
        let computer = comp == 0;
        let r = Self::milling_radius(h, dia, subtract);
        let s = if p.conventional { -1.0 } else { 1.0 };
        let n = scale3(Self::axis_of(h), s);
        let b = h.at(cy.bottom());
        let e = polar_xy(b, r, 0.0);
        let a = polar_xy(h.point, r, -s * t);
        let q0 = if computer { a } else { h.point };
        let approach = Hole {
            cycle: cy,
            point: q0,
            axis: h.axis,
            flags: 0,
        };
        self.preliminary(&approach);
        if cy.clearance > cy.retract {
            self.rapid(approach.at(cy.retract), 0);
        }
        if cy.retract > cy.stock {
            self.feed(approach.at(cy.stock), p.feed, CUTTING);
        }
        if r <= TOLERANCE {
            self.feed(b, p.feed, PLUNGE | FLAG_ENTER | FLAG_LEAVE);
        } else {
            if !computer {
                self.feed(h.at_of(a, cy.stock), p.feed, CUTTING | comp);
            }
            self.helix(h, b, e, n, t, p.feed, CUTTING | comp | FLAG_ENTER);
            let leave = if repeat { 0 } else { FLAG_LEAVE };
            self.circle(b, n, p.feed, CUTTING | comp | leave);
            if repeat {
                self.circle(b, n, p.feed, CUTTING | FLAG_LEAVE | comp);
            }
            if computer {
                let from = self.current.unwrap_or(e);
                self.arc(scale3(add3(from, b), 0.5), b, n, p.feed, LEAD_OUT);
            } else {
                self.feed(b, p.feed, CUTTING);
            }
        }
        self.finish_milling(h, last_point);
        Ok(())
    }

    fn finish_milling(&mut self, h: &Hole<'_>, last_point: bool) {
        let cy = h.cycle;
        let cur = self.current.unwrap_or(h.point);
        self.rapid(h.at_of(cur, cy.clearance), 0);
        if last_point {
            let z = self.current.map_or(cy.clearance, |c| h.height(c));
            self.rapid(h.at(z), 0);
        }
    }

    fn thread_mill(
        &mut self,
        h: &Hole<'_>,
        left: bool,
        last_point: bool,
    ) -> Result<(), CycleError> {
        let passes = Self::pass_diameters(h)?;
        let n_pass = passes.len();
        for (k, dia) in passes.into_iter().enumerate() {
            let runs = if h.cycle.parameters.repeat && k + 1 == n_pass {
                2
            } else {
                1
            };
            for _ in 0..runs {
                self.thread_pass(h, dia, left, last_point)?;
            }
        }
        Ok(())
    }

    fn thread_pass(
        &mut self,
        h: &Hole<'_>,
        dia: f64,
        left: bool,
        last_point: bool,
    ) -> Result<(), CycleError> {
        let cy = h.cycle;
        let p = &cy.parameters;
        let t = Self::thread_sweep(h)?;
        let (comp, subtract) = compensation(
            p.compensation,
            p.conventional,
            cy.force_computer_compensation,
        )
        .ok_or(CycleError::Failed)?;
        let r = Self::milling_radius(h, dia, subtract);
        if r <= TOLERANCE {
            return Err(CycleError::Failed);
        }
        let s = if p.conventional { -1.0 } else { 1.0 };
        let n = scale3(Self::axis_of(h), s);
        let top_down = p.conventional == !left;
        let b = h.at(cy.bottom());
        let e = polar_xy(b, r, 0.0);
        let a = if top_down { -t } else { t };
        let tp = polar_xy(h.at(cy.stock), r, a);
        self.preliminary(h);
        if cy.clearance > cy.retract {
            self.rapid(h.at(cy.retract), 0);
        }
        if cy.retract > cy.stock {
            self.feed(h.at(cy.stock), p.feed, CUTTING);
        }
        let flags = CUTTING | comp | FLAG_ENTER | FLAG_LEAVE;
        if top_down {
            self.feed(tp, p.feed, CUTTING);
            self.helix(h, b, e, n, t, p.feed, flags);
        } else {
            self.feed(b, p.feed, CUTTING);
            self.feed(e, p.feed, CUTTING | comp);
            self.helix(h, b, tp, n, t, p.feed, flags);
        }
        if p.dwell >= TOLERANCE {
            self.output.push(CycleOutput::Dwell(p.dwell));
        }
        if top_down {
            self.feed(b, p.feed, CUTTING);
        } else {
            self.feed([h.point[0], h.point[1], tp[2]], p.feed, CUTTING);
        }
        self.finish_milling(h, last_point);
        Ok(())
    }

    /// Thread turning in world X (radial) and Z (axial), whatever the spindle axis; the feed is
    /// the pitch (per revolution). No checks, no approach, point flags ignored.
    fn thread_turn(&mut self, cycle: &Cycle) {
        let p = &cycle.parameters;
        let (ix, iz) = (p.incremental_x, p.incremental_z);
        let xc = cycle.clearance;
        let start_z = self.current.map_or(f64::INFINITY, |c| c[2]);
        for pt in &cycle.points {
            let q = pt.position;
            let cur = self.current.unwrap_or([f64::INFINITY; 3]);
            self.rapid([cur[0], cur[1], q[2] - iz], 0);
            let cur = self.current.unwrap_or([f64::INFINITY; 3]);
            self.rapid([xc, cur[1], q[2] - iz], 0);
            self.rapid([q[0] - ix, cur[1], q[2] - iz], 0);
            self.feed(q, p.pitch, CUTTING | FLAG_ENTER | FLAG_LEAVE);
            self.rapid([xc, q[1], q[2]], 0);
        }
        let cur = self.current.unwrap_or([f64::INFINITY; 3]);
        self.rapid([cur[0], cur[1], start_z], 0);
    }

    fn back_bore(&mut self, h: &Hole<'_>) {
        let cy = h.cycle;
        let p = &cy.parameters;
        self.open(h, kind::BACK_BORING);
        let initial = self.current.map(|c| h.height(c));
        let s = if p.shift > 0.0 {
            Self::shifted(h)
        } else {
            h.point
        };
        self.preliminary(h);
        if cy.clearance > cy.retract {
            self.rapid(h.at(cy.retract), 0);
            self.rapid(h.at_of(s, cy.retract), 0);
        } else {
            self.rapid(h.at_of(s, cy.clearance), 0);
        }
        let bottom = cy.bottom();
        self.command(command::STOP_SPINDLE);
        self.rapid(h.at_of(s, bottom), 0);
        self.rapid(h.at(bottom), 0);
        self.command(command::START_SPINDLE);
        let top = bottom + p.back_bore_distance;
        self.feed(h.at(top), p.feed, CUTTING | FLAG_ENTER | FLAG_LEAVE);
        if p.dwell >= TOLERANCE {
            self.output.push(CycleOutput::Dwell(p.dwell));
        }
        self.command(command::STOP_SPINDLE);
        self.command(command::ORIENT_SPINDLE);
        self.rapid(h.at_of(s, top), 0);
        if top < cy.retract {
            self.rapid(h.at_of(s, cy.retract), 0);
        }
        let z = self.current.map_or(cy.retract, |c| h.height(c));
        self.rapid(h.at(if z < cy.retract { cy.retract } else { z }), 0);
        self.command(command::START_SPINDLE);
        let z = self.final_height(h, initial);
        self.rapid_always(h.at(z));
        self.close(h);
    }

    /// Expands every hole of a record, in order.
    ///
    /// # Errors
    /// Kinds that are not hole cycles (0, 19–21, unknown), pecks that shrink to zero, or too
    /// many pecks.
    pub fn expand(&mut self, cycle: &Cycle) -> Result<(), CycleError> {
        let k = cycle.parameters.kind;
        if k == kind::THREAD_TURNING {
            self.thread_turn(cycle);
            return Ok(());
        }
        let probing = (27..=73).contains(&k) && k != kind::PROBING_CIRCULAR_HOLE;
        if probing {
            return Ok(());
        }
        if !matches!(k, 1..=18 | 22..=26 | kind::PROBING_CIRCULAR_HOLE) {
            return Err(CycleError::NotAHoleCycle(k));
        }
        let tilted = cycle.tilted();
        let count = cycle.points.len();
        for (index, pt) in cycle.points.iter().enumerate() {
            let last_point = index + 1 == count;
            // The milling cycles get the repeat value in place of the point flags.
            let flags = if matches!(k, 18 | 22..=24) {
                u32::from(cycle.parameters.repeat)
            } else {
                pt.flags
            };
            let hole = Hole {
                cycle,
                point: pt.position,
                axis: if tilted {
                    Some(pt.axis.unwrap_or([0.0, 0.0, 1.0]))
                } else {
                    None
                },
                flags,
            };
            let p = &cycle.parameters;
            let hand = if p.right_hand { BIT_RIGHT } else { BIT_LEFT };
            match k {
                kind::DRILLING | kind::CUSTOM | kind::PROBE | kind::PROBING_CIRCULAR_HOLE => {
                    self.single(&hole, 0, false, kind::DRILLING);
                }
                kind::COUNTERBORING | kind::BREAK_THROUGH_DRILLING | kind::GUN_DRILLING => {
                    self.single(&hole, 0, true, k);
                }
                kind::REAMING => self.single(&hole, BIT_FEED_OUT, false, k),
                kind::BORING => self.single(&hole, BIT_FEED_OUT, true, k),
                kind::STOP_BORING => self.single(&hole, BIT_SPINDLE_STOP, true, kind::DRILLING),
                kind::FINE_BORING => {
                    self.single(&hole, BIT_SPINDLE_STOP | BIT_ORIENT_SHIFT, true, k);
                }
                kind::TAPPING => {
                    self.single(&hole, BIT_FEED_OUT | BIT_SYNC | hand, false, k);
                }
                kind::LEFT_TAPPING => {
                    self.single(&hole, BIT_FEED_OUT | BIT_SYNC | BIT_LEFT, false, k);
                }
                kind::RIGHT_TAPPING => {
                    self.single(&hole, BIT_FEED_OUT | BIT_SYNC | BIT_RIGHT, false, k);
                }
                kind::CHIP_BREAKING => self.peck(
                    &hole,
                    0,
                    p.accumulated_depth,
                    p.back_off,
                    p.dwell_after_back_off,
                    k,
                )?,
                kind::DEEP_DRILLING => self.peck(&hole, 0, 0.0, -1.0, 0.0, k)?,
                kind::TAPPING_WITH_CHIP_BREAKING => self.peck(
                    &hole,
                    BIT_FEED_OUT | BIT_SYNC | hand,
                    p.accumulated_depth,
                    p.back_off,
                    0.0,
                    k,
                )?,
                kind::LEFT_TAPPING_WITH_CHIP_BREAKING => self.peck(
                    &hole,
                    BIT_FEED_OUT | BIT_SYNC | BIT_LEFT,
                    p.accumulated_depth,
                    p.back_off,
                    0.0,
                    k,
                )?,
                kind::RIGHT_TAPPING_WITH_CHIP_BREAKING => self.peck(
                    &hole,
                    BIT_FEED_OUT | BIT_SYNC | BIT_RIGHT,
                    p.accumulated_depth,
                    p.back_off,
                    0.0,
                    k,
                )?,
                kind::BACK_BORING => self.back_bore(&hole),
                kind::CIRCULAR_POCKET_MILLING => self.circular_pocket(&hole)?,
                kind::BORE_MILLING => self.bore_mill(&hole, last_point)?,
                kind::THREAD_MILLING => self.thread_mill(&hole, !p.right_hand, last_point)?,
                kind::LEFT_THREAD_MILLING => self.thread_mill(&hole, true, last_point)?,
                _ => return Err(CycleError::NotAHoleCycle(k)),
            }
        }
        Ok(())
    }
}

/// A named value of a written cycle record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RecordValue {
    /// Clearance.
    Clearance,
    /// Retract.
    Retract,
    /// Stock.
    Stock,
    /// Depth.
    Depth,
    /// Feed rate.
    Feed,
    /// Dwell.
    Dwell,
    /// Lateral shift.
    Shift,
    /// First peck (written as the incremental depth).
    FirstPeck,
    /// Peck reduction.
    PeckReduction,
    /// Minimum peck.
    MinimumPeck,
    /// The chip-breaking writer's accumulation depth, under a name the expansion does not read.
    WrittenAccumulation,
    /// Dwell after a chip-break back-off.
    DwellAfterBackOff,
}

/// A cycle record as the writers produce it.
#[derive(Clone, Debug, PartialEq)]
pub struct WrittenRecord {
    /// Kind.
    pub kind: u32,
    /// Values in written order.
    pub values: Vec<(RecordValue, f64)>,
    /// Points written as feed-0, flag-0 linear moves.
    pub points: Vec<[f64; 3]>,
}

/// The heights and values handed to a record writer.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WriterInput {
    /// Clearance.
    pub clearance: f64,
    /// Retract.
    pub retract: f64,
    /// True top of the hole (never read by the writers).
    pub stock: f64,
    /// Depth.
    pub depth: f64,
    /// Feed rate.
    pub feed: f64,
    /// Dwell.
    pub dwell: f64,
    /// Shift (fine boring).
    pub shift: f64,
    /// First peck.
    pub first_peck: f64,
    /// Peck reduction.
    pub peck_reduction: f64,
    /// Minimum peck.
    pub minimum_peck: f64,
    /// Accumulation depth (chip breaking).
    pub accumulated_depth: f64,
    /// Dwell after back-off (chip breaking).
    pub dwell_after_back_off: f64,
}

/// Writes a cycle record for `kind` at `points`, advancing `current` past every written point
/// (points equal to the current position are skipped). The stock value written is the retract
/// value. Drilling, deep drilling and chip breaking leave `current` at the last point raised to
/// clearance; the others leave it at the last raw point. `None` for kinds without a writer.
#[must_use]
pub fn write_record(
    kind: u32,
    input: &WriterInput,
    points: &[[f64; 3]],
    current: &mut Option<[f64; 3]>,
) -> Option<WrittenRecord> {
    use RecordValue as V;
    let i = input;
    let mut values = vec![
        (V::Clearance, i.clearance),
        (V::Retract, i.retract),
        (V::Stock, i.retract),
        (V::Depth, i.depth),
        (V::Feed, i.feed),
    ];
    let optional = |v: &mut Vec<(V, f64)>, name, x: f64| {
        if x >= TOLERANCE {
            v.push((name, x));
        }
    };
    match kind {
        kind::DRILLING
        | kind::TAPPING
        | kind::LEFT_TAPPING
        | kind::RIGHT_TAPPING
        | kind::REAMING => {}
        kind::COUNTERBORING | kind::BORING | kind::STOP_BORING => {
            values.push((V::Dwell, i.dwell));
        }
        kind::FINE_BORING => {
            values.push((V::Dwell, i.dwell));
            values.push((V::Shift, i.shift));
        }
        kind::DEEP_DRILLING => {
            values.push((V::FirstPeck, i.first_peck));
            optional(&mut values, V::PeckReduction, i.peck_reduction);
            optional(&mut values, V::MinimumPeck, i.minimum_peck);
            optional(&mut values, V::Dwell, i.dwell);
        }
        kind::CHIP_BREAKING => {
            values.push((V::FirstPeck, i.first_peck));
            optional(&mut values, V::PeckReduction, i.peck_reduction);
            optional(&mut values, V::MinimumPeck, i.minimum_peck);
            optional(&mut values, V::WrittenAccumulation, i.accumulated_depth);
            optional(&mut values, V::Dwell, i.dwell);
            optional(&mut values, V::DwellAfterBackOff, i.dwell_after_back_off);
        }
        _ => return None,
    }
    let mut written = Vec::new();
    for p in points {
        if *current == Some(*p) {
            continue;
        }
        written.push(*p);
        *current = Some(*p);
    }
    if matches!(
        kind,
        kind::DRILLING | kind::DEEP_DRILLING | kind::CHIP_BREAKING
    ) && let Some(last) = points.last()
    {
        *current = Some([last[0], last[1], i.clearance]);
    }
    Some(WrittenRecord {
        kind,
        values,
        points: written,
    })
}

impl WrittenRecord {
    /// The record as the expansion reads it: the writer-only accumulation name is dropped and
    /// fine boring has no orientation.
    #[must_use]
    pub fn to_cycle(&self) -> Cycle {
        let mut p = CycleParameters {
            kind: self.kind,
            right_hand: true,
            back_off: -1.0,
            ..CycleParameters::default()
        };
        for (name, v) in &self.values {
            match name {
                RecordValue::Clearance => p.clearance = Some(*v),
                RecordValue::Retract => p.retract = Some(*v),
                RecordValue::Stock => p.stock = Some(*v),
                RecordValue::Depth => p.depth = *v,
                RecordValue::Feed => p.feed = *v,
                RecordValue::Dwell => p.dwell = *v,
                RecordValue::Shift => p.shift = *v,
                RecordValue::FirstPeck => p.first_peck = *v,
                RecordValue::PeckReduction => p.peck_reduction = *v,
                RecordValue::MinimumPeck => p.minimum_peck = *v,
                RecordValue::DwellAfterBackOff => p.dwell_after_back_off = *v,
                RecordValue::WrittenAccumulation => {}
            }
        }
        let points = self
            .points
            .iter()
            .map(|&position| CyclePoint {
                position,
                axis: None,
                flags: 0,
            })
            .collect();
        Cycle::new(p, points)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params(k: u32) -> CycleParameters {
        CycleParameters {
            kind: k,
            clearance: Some(10.0),
            retract: Some(5.0),
            stock: Some(0.0),
            depth: 8.0,
            feed: 100.0,
            right_hand: true,
            back_off: -1.0,
            ..CycleParameters::default()
        }
    }

    fn one(p: CycleParameters) -> Cycle {
        Cycle::new(
            p,
            vec![CyclePoint {
                position: [1.0, 2.0, 0.0],
                axis: None,
                flags: 0,
            }],
        )
    }

    fn run(c: &Cycle, start: Option<[f64; 3]>) -> Vec<CycleOutput> {
        let mut e = Expander::new();
        e.current = start;
        e.expand(c).unwrap();
        e.output
    }

    fn rapid(x: f64, y: f64, z: f64) -> CycleOutput {
        CycleOutput::Rapid {
            target: [x, y, z],
            flags: 0,
        }
    }

    fn lin(z: f64, flags: u32) -> CycleOutput {
        CycleOutput::Linear {
            target: [1.0, 2.0, z],
            feed: 100.0,
            flags,
        }
    }

    #[test]
    fn heights_are_normalised() {
        let c = Cycle::new(
            CycleParameters {
                retract: Some(2.0),
                stock: Some(3.0),
                ..CycleParameters::default()
            },
            vec![],
        );
        assert_eq!((c.clearance, c.retract, c.stock), (3.0, 3.0, 3.0));
        let c = Cycle::new(
            CycleParameters {
                clearance: Some(7.0),
                ..CycleParameters::default()
            },
            vec![],
        );
        assert_eq!((c.clearance, c.retract, c.stock), (7.0, 7.0, 7.0));
        assert_eq!(movement_flags(movement::CUTTING), 0x20000);
        assert_eq!(movement_flags(movement::LEAD_OUT), 0x30000);
        assert_eq!(movement_flags(17), 0x10004);
    }

    #[test]
    fn drilling_from_an_unknown_position_ends_with_a_duplicate_rapid() {
        let out = run(&one(params(kind::DRILLING)), None);
        assert_eq!(
            out,
            vec![
                rapid(1.0, 2.0, 10.0),
                rapid(1.0, 2.0, 5.0),
                lin(-8.0, CUTTING | FLAG_ENTER | FLAG_LEAVE),
                rapid(1.0, 2.0, 10.0),
                rapid(1.0, 2.0, 10.0),
            ]
        );
    }

    #[test]
    fn preliminary_motion_from_above_and_below_clearance() {
        let c = one(params(kind::DRILLING));
        let out = run(&c, Some([5.0, 5.0, 20.0]));
        assert_eq!(&out[..2], &[rapid(1.0, 2.0, 20.0), rapid(1.0, 2.0, 10.0)]);
        let out = run(&c, Some([5.0, 5.0, 3.0]));
        assert_eq!(&out[..2], &[rapid(5.0, 5.0, 10.0), rapid(1.0, 2.0, 10.0)]);
        // The preliminary rapids leave the current position alone, so the retract rapid is
        // compared with the stale position: starting at the hole's retract point drops it.
        let out = run(&c, Some([1.0, 2.0, 5.0]));
        assert_eq!(out[2], lin(-8.0, CUTTING | FLAG_ENTER | FLAG_LEAVE));
        // Returning to the initial height when the point asks for it.
        let mut c = c;
        c.points[0].flags = FLAG_RETURN_TO_INITIAL;
        let out = run(&c, Some([1.0, 2.0, 30.0]));
        assert_eq!(out.last(), Some(&rapid(1.0, 2.0, 30.0)));
    }

    #[test]
    fn boring_feeds_out_and_dwells() {
        let mut p = params(kind::BORING);
        p.dwell = 0.5;
        let out = run(&one(p), None);
        assert_eq!(
            &out[2..],
            &[
                lin(-8.0, CUTTING | FLAG_ENTER),
                CycleOutput::Dwell(0.5),
                lin(5.0, LEAD_OUT | FLAG_LEAVE),
                rapid(1.0, 2.0, 10.0),
            ]
        );
        // Reaming has no dwell.
        let mut p = params(kind::REAMING);
        p.dwell = 0.5;
        assert!(!run(&one(p), None).contains(&CycleOutput::Dwell(0.5)));
    }

    #[test]
    fn right_tapping_reverses_the_spindle_and_synchronises() {
        let out = run(&one(params(kind::RIGHT_TAPPING)), None);
        assert_eq!(
            &out[2..],
            &[
                CycleOutput::Command(command::SPINDLE_CW),
                CycleOutput::Command(command::SYNC_ON),
                lin(-8.0, CUTTING | FLAG_ENTER),
                CycleOutput::Command(command::SPINDLE_CCW),
                lin(5.0, LEAD_OUT | FLAG_LEAVE),
                CycleOutput::Command(command::SYNC_OFF),
                rapid(1.0, 2.0, 10.0),
            ]
        );
        // Tapping takes the hand from the tool.
        let mut p = params(kind::TAPPING);
        p.right_hand = false;
        let out = run(&one(p), None);
        assert_eq!(out[2], CycleOutput::Command(command::SPINDLE_CCW));
    }

    #[test]
    fn fine_boring_shifts_at_the_bottom() {
        let mut p = params(kind::FINE_BORING);
        p.shift = 0.5;
        p.shift_orientation = std::f64::consts::FRAC_PI_2;
        let out = run(&one(p), None);
        let CycleOutput::Linear { target, .. } = out[5] else {
            panic!("{out:?}");
        };
        assert!((target[0] - 1.0).abs() < 1e-12 && (target[1] - 2.5).abs() < 1e-12);
        assert_eq!(out[2], lin(-8.0, CUTTING | FLAG_ENTER | FLAG_LEAVE));
        assert_eq!(out[3], CycleOutput::Command(command::STOP_SPINDLE));
        assert_eq!(out[4], CycleOutput::Command(command::ORIENT_SPINDLE));
    }

    #[test]
    fn deep_drilling_retracts_fully_and_reapproaches() {
        let mut p = params(kind::DEEP_DRILLING);
        p.first_peck = 3.0;
        let out = run(&one(p), None);
        let reapproach = |z| CycleOutput::Rapid {
            target: [1.0, 2.0, z],
            flags: FLAG_REAPPROACH,
        };
        assert_eq!(
            &out[2..],
            &[
                lin(-3.0, CUTTING | 3),
                rapid(1.0, 2.0, 5.0),
                reapproach(-3.0 + 0.125),
                lin(-6.0, CUTTING | 3),
                rapid(1.0, 2.0, 5.0),
                reapproach(-6.0 + 0.125),
                lin(-8.0, CUTTING | 3),
                rapid(1.0, 2.0, 10.0),
            ]
        );
    }

    #[test]
    fn chip_breaking_backs_off_until_the_accumulated_depth() {
        let mut p = params(kind::CHIP_BREAKING);
        p.first_peck = 2.0;
        p.peck_reduction = 0.5;
        p.minimum_peck = 1.0;
        p.accumulated_depth = 4.0;
        p.dwell_after_back_off = 0.25;
        let mut c = one(p);
        c.unit = CycleUnit::Inches;
        let out = run(&c, None);
        let feeds: Vec<(f64, u32)> = out
            .iter()
            .filter_map(|o| match o {
                CycleOutput::Linear { target, flags, .. } => Some((target[2], *flags)),
                _ => None,
            })
            .collect();
        // Pecks of 2, 1.5, 1, 1, ... with a 0.005 back-off until 4 has been cut, then a full
        // retract.
        assert_eq!(
            feeds,
            vec![
                (-2.0, CUTTING | 3),
                (-2.0 + 0.005, CUTTING),
                (-3.5, CUTTING | 3),
                (-3.5 + 0.005, CUTTING),
                (-4.5, CUTTING | 3),
                (-5.5, CUTTING | 3),
                (-5.5 + 0.005, CUTTING),
                (-6.5, CUTTING | 3),
                (-6.5 + 0.005, CUTTING),
                (-7.5, CUTTING | 3),
                (-7.5 + 0.005, CUTTING),
                (-8.0, CUTTING | 3),
            ]
        );
        assert_eq!(
            out.iter()
                .filter(|o| **o == CycleOutput::Dwell(0.25))
                .count(),
            5
        );
        // No first peck: no output at all.
        let mut p = params(kind::DEEP_DRILLING);
        p.first_peck = 0.0;
        assert!(run(&one(p), None).is_empty());
    }

    #[test]
    fn back_boring_moves_around_the_shift() {
        let mut p = params(kind::BACK_BORING);
        p.shift = 1.0;
        p.back_bore_distance = 2.0;
        let out = run(&one(p), None);
        assert_eq!(
            out,
            vec![
                rapid(1.0, 2.0, 10.0),
                rapid(1.0, 2.0, 5.0),
                rapid(2.0, 2.0, 5.0),
                CycleOutput::Command(command::STOP_SPINDLE),
                rapid(2.0, 2.0, -8.0),
                rapid(1.0, 2.0, -8.0),
                CycleOutput::Command(command::START_SPINDLE),
                lin(-6.0, CUTTING | 3),
                CycleOutput::Command(command::STOP_SPINDLE),
                CycleOutput::Command(command::ORIENT_SPINDLE),
                rapid(2.0, 2.0, -6.0),
                rapid(2.0, 2.0, 5.0),
                rapid(1.0, 2.0, 5.0),
                CycleOutput::Command(command::START_SPINDLE),
                rapid(1.0, 2.0, 10.0),
            ]
        );
    }

    #[test]
    fn kinds_without_an_expansion() {
        let mut e = Expander::new();
        for k in [0, 19, 20, 21, 99] {
            assert_eq!(e.expand(&one(params(k))), Err(CycleError::NotAHoleCycle(k)));
        }
        e.expand(&one(params(30))).unwrap();
        assert!(e.output.is_empty());
        e.expand(&one(params(kind::PROBING_CIRCULAR_HOLE))).unwrap();
        assert_eq!(e.output.len(), 5);
    }

    #[test]
    fn grouping_and_tilted_records() {
        let mut c = one(params(kind::STOP_BORING));
        c.grouping = true;
        let out = run(&c, None);
        assert_eq!(out[0], CycleOutput::GroupOpen(kind::DRILLING));
        assert_eq!(out.last(), Some(&CycleOutput::GroupClose));
        assert!(out.contains(&CycleOutput::Command(command::STOP_SPINDLE)));
        assert!(out.contains(&CycleOutput::Command(command::START_SPINDLE)));
        // Tilted: one rapid with the axis straight to the point, heights along the axis.
        let mut c = one(params(kind::DRILLING));
        c.points[0].axis = Some([0.0, 0.0, 1.0]);
        let out = run(&c, None);
        assert_eq!(
            out[0],
            CycleOutput::RapidWithAxis {
                target: [1.0, 2.0, 0.0],
                axis: [0.0, 0.0, 1.0],
            }
        );
        assert_eq!(out[1], rapid(1.0, 2.0, 5.0));
    }

    #[test]
    fn writer_quirks() {
        let input = WriterInput {
            clearance: 10.0,
            retract: 5.0,
            stock: 0.0,
            depth: 8.0,
            feed: 100.0,
            first_peck: 2.0,
            accumulated_depth: 4.0,
            shift: 0.5,
            ..WriterInput::default()
        };
        let mut cur = Some([1.0, 2.0, 0.0]);
        let r = write_record(
            kind::CHIP_BREAKING,
            &input,
            &[[1.0, 2.0, 0.0], [3.0, 4.0, 0.0]],
            &mut cur,
        )
        .unwrap();
        // The stock value is the retract value; a point at the current position is skipped.
        assert_eq!(r.values[2], (RecordValue::Stock, 5.0));
        assert_eq!(r.points, vec![[3.0, 4.0, 0.0]]);
        assert_eq!(cur, Some([3.0, 4.0, 10.0]));
        // The accumulation depth is lost on reading, so every peck retracts fully.
        let c = r.to_cycle();
        assert_eq!(c.parameters.accumulated_depth, 0.0);
        assert_eq!(c.bottom(), -3.0);
        // Fine boring writes the shift but no orientation; boring always writes its dwell.
        let mut cur = None;
        let r = write_record(kind::FINE_BORING, &input, &[[0.0; 3]], &mut cur).unwrap();
        assert_eq!(r.values.last(), Some(&(RecordValue::Shift, 0.5)));
        assert_eq!(cur, Some([0.0; 3]));
        let r = write_record(kind::BORING, &input, &[], &mut None).unwrap();
        assert_eq!(r.values.last(), Some(&(RecordValue::Dwell, 0.0)));
        assert!(write_record(kind::BACK_BORING, &input, &[], &mut None).is_none());
    }

    fn milling(k: u32) -> CycleParameters {
        CycleParameters {
            kind: k,
            clearance: Some(10.0),
            retract: Some(5.0),
            stock: Some(0.0),
            depth: 4.0,
            feed: 100.0,
            plunge_feed: 50.0,
            right_hand: true,
            back_off: -1.0,
            steps: 1,
            tool_diameter: 6.0,
            ..CycleParameters::default()
        }
    }

    fn at_origin(p: CycleParameters) -> Cycle {
        Cycle::new(
            p,
            vec![CyclePoint {
                position: [0.0, 0.0, 0.0],
                axis: None,
                flags: 0,
            }],
        )
    }

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    #[test]
    fn circular_pocket_spirals_out_by_the_stepover() {
        let mut p = milling(kind::CIRCULAR_POCKET_MILLING);
        p.diameter = 16.0;
        p.stepover = 2.0;
        p.incremental_depth = 2.5;
        let out = run(&at_origin(p.clone()), None);
        // Retract to stock with the plunge feed, then two levels (-2.5 and the bottom -4).
        assert_eq!(
            out[2],
            CycleOutput::Linear {
                target: [0.0; 3],
                feed: 50.0,
                flags: PLUNGE
            }
        );
        let plunges: Vec<f64> = out
            .iter()
            .filter_map(|o| match o {
                CycleOutput::Linear { target, flags, .. } if *flags == PLUNGE => Some(target[2]),
                _ => None,
            })
            .collect();
        assert_eq!(plunges, vec![0.0, -2.5, -4.0]);
        // Radius (16 - 6) / 2 = 5, growing by 1 every half turn: five half circles, alternating
        // sides, then the full circle at 5 ending the cut.
        let arcs: Vec<(f64, u32, bool)> = out
            .iter()
            .filter_map(|o| match o {
                CycleOutput::Arc {
                    end, flags, full, ..
                } if end[2] == -2.5 => Some((end[0], *flags, *full)),
                _ => None,
            })
            .collect();
        assert_eq!(
            arcs,
            vec![
                (1.0, CUTTING | FLAG_ENTER, false),
                (-2.0, CUTTING, false),
                (3.0, CUTTING, false),
                (-4.0, CUTTING, false),
                (5.0, CUTTING, false),
                (5.0, CUTTING | FLAG_LEAVE, true),
            ]
        );
        assert_eq!(out.last(), Some(&rapid(0.0, 0.0, 10.0)));
        // Repeat adds a second circle on the last level only.
        p.repeat = true;
        let out = run(&at_origin(p.clone()), None);
        let full = out
            .iter()
            .filter(|o| matches!(o, CycleOutput::Arc { full: true, .. }))
            .count();
        assert_eq!(full, 3);
        // A hole no wider than the tool is drilled with the plunge feed.
        p.diameter = 6.0;
        let out = run(&at_origin(p.clone()), None);
        assert!(out.iter().any(|o| matches!(
            o,
            CycleOutput::Linear { feed, flags, .. } if *feed == 50.0 && *flags == CUTTING | 3
        )));
        let fail = |q: CycleParameters| Expander::new().expand(&at_origin(q));
        let mut q = milling(kind::CIRCULAR_POCKET_MILLING);
        q.diameter = 16.0;
        q.stepover = 2.0;
        assert_eq!(fail(q.clone()), Err(CycleError::Code(4)));
        q.incremental_depth = 1.0;
        q.stepover = 0.0;
        assert_eq!(fail(q.clone()), Err(CycleError::Code(3)));
        q.diameter = 0.0;
        assert_eq!(fail(q), Err(CycleError::Code(5)));
    }

    #[test]
    fn bore_milling_helix_pieces_and_lead_out() {
        let mut p = milling(kind::BORE_MILLING);
        p.diameter = 16.0;
        p.pitch = 1.0;
        let out = run(&at_origin(p.clone()), None);
        // Four turns: 8π split into 1 + trunc(8π / (3π/2)) = 6 pieces, ending at angle 0.
        let pieces: Vec<&CycleOutput> = out
            .iter()
            .filter(|o| matches!(o, CycleOutput::Arc { full: false, .. }))
            .collect();
        assert_eq!(pieces.len(), 7);
        let CycleOutput::Arc { end, flags, .. } = pieces[5] else {
            unreachable!()
        };
        assert!(close(*end, [5.0, 0.0, -4.0]));
        assert_eq!(*flags, CUTTING);
        let CycleOutput::Arc { flags, .. } = pieces[0] else {
            unreachable!()
        };
        assert_eq!(*flags, CUTTING | FLAG_ENTER | FLAG_PIECE);
        // Start on the circle at -4 turns (climb), approached at clearance.
        assert!(close(
            match out[0] {
                CycleOutput::Rapid { target, .. } => target,
                _ => unreachable!(),
            },
            [5.0, 0.0, 10.0]
        ));
        // Lead-out: half circle to the bottom centre, marked as lead-out only.
        let CycleOutput::Arc {
            end, flags, center, ..
        } = pieces[6]
        else {
            unreachable!()
        };
        assert!(close(*end, [0.0, 0.0, -4.0]));
        assert!(close(*center, [2.5, 0.0, -4.0]));
        assert_eq!(*flags, LEAD_OUT);
        // Control compensation: approach at the centre, flagged lead-in line, tool not taken off.
        p.compensation = 1;
        let out = run(&at_origin(p.clone()), None);
        assert!(out.iter().any(|o| matches!(
            o,
            CycleOutput::Linear { target, flags, .. }
                if close(*target, [8.0, 0.0, 0.0]) && *flags == CUTTING | FLAG_COMP_LEFT
        )));
        // Two steps: the smaller diameter first.
        p.compensation = 0;
        p.steps = 2;
        p.stepover = 1.0;
        let out = run(&at_origin(p.clone()), None);
        let starts: Vec<[f64; 3]> = out
            .iter()
            .filter_map(|o| match o {
                CycleOutput::Arc {
                    full: true, end, ..
                } => Some(*end),
                _ => None,
            })
            .collect();
        assert!(close(starts[0], [4.0, 0.0, -4.0]) && close(starts[1], [5.0, 0.0, -4.0]));
        p.steps = 0;
        assert!(run(&at_origin(p.clone()), None).is_empty());
        p.steps = 1;
        p.pitch = 0.0;
        assert_eq!(
            Expander::new().expand(&at_origin(p.clone())),
            Err(CycleError::Code(2))
        );
        p.pitch = 0.001;
        assert_eq!(
            Expander::new().expand(&at_origin(p)),
            Err(CycleError::Code(7))
        );
    }

    #[test]
    fn short_helix_is_one_arc_centred_at_the_start_height() {
        let mut p = milling(kind::BORE_MILLING);
        p.diameter = 16.0;
        p.pitch = 4.5;
        let out = run(&at_origin(p), None);
        let CycleOutput::Arc {
            center, end, flags, ..
        } = out
            .iter()
            .find(|o| matches!(o, CycleOutput::Arc { .. }))
            .unwrap()
        else {
            unreachable!()
        };
        assert!(close(*center, [0.0, 0.0, 0.0]));
        assert!(close(*end, [5.0, 0.0, -4.0]));
        assert_eq!(*flags, CUTTING | FLAG_ENTER);
    }

    #[test]
    fn thread_milling_direction_and_repeat() {
        let mut p = milling(kind::THREAD_MILLING);
        p.diameter = 16.0;
        p.pitch = 2.0;
        p.dwell = 0.5;
        // Right hand, climb: bottom-up from the bottom point at angle 0 to the top.
        let out = run(&at_origin(p.clone()), None);
        assert!(out.contains(&CycleOutput::Linear {
            target: [0.0, 0.0, -4.0],
            feed: 100.0,
            flags: CUTTING,
        }));
        assert!(out.contains(&CycleOutput::Dwell(0.5)));
        let last_arc = out
            .iter()
            .rev()
            .find_map(|o| match o {
                CycleOutput::Arc { end, flags, .. } => Some((*end, *flags)),
                _ => None,
            })
            .unwrap();
        assert!(close(last_arc.0, [5.0, 0.0, 0.0]));
        assert_eq!(last_arc.1, CUTTING | FLAG_LEAVE);
        // Left hand, climb: top-down.
        let mut l = p.clone();
        l.kind = kind::LEFT_THREAD_MILLING;
        let out = run(&at_origin(l), None);
        let first_feed_after_stock = out.iter().find_map(|o| match o {
            CycleOutput::Linear { target, .. } if target[0] != 0.0 => Some(*target),
            _ => None,
        });
        assert!(close(first_feed_after_stock.unwrap(), [5.0, 0.0, 0.0]));
        // Repeat runs the whole last pass twice.
        p.repeat = true;
        let dwells = run(&at_origin(p.clone()), None)
            .iter()
            .filter(|o| **o == CycleOutput::Dwell(0.5))
            .count();
        assert_eq!(dwells, 2);
        // No radius left after the tool: failure without a code.
        p.diameter = 6.0;
        assert_eq!(
            Expander::new().expand(&at_origin(p)),
            Err(CycleError::Failed)
        );
    }

    #[test]
    fn thread_turning_feeds_at_the_pitch() {
        let mut p = milling(kind::THREAD_TURNING);
        p.pitch = 1.5;
        p.incremental_x = 0.5;
        p.incremental_z = 2.0;
        let c = Cycle::new(
            p,
            vec![CyclePoint {
                position: [20.0, 0.0, -10.0],
                axis: None,
                flags: 0,
            }],
        );
        let out = run(&c, Some([30.0, 0.0, 5.0]));
        assert_eq!(
            out,
            vec![
                rapid(30.0, 0.0, -12.0),
                rapid(10.0, 0.0, -12.0),
                rapid(19.5, 0.0, -12.0),
                CycleOutput::Linear {
                    target: [20.0, 0.0, -10.0],
                    feed: 1.5,
                    flags: CUTTING | 3
                },
                rapid(10.0, 0.0, -10.0),
                rapid(10.0, 0.0, 5.0),
            ]
        );
    }
}
