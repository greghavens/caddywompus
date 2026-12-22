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
}

impl std::fmt::Display for CycleError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            CycleError::NotAHoleCycle(k) => write!(f, "cycle kind {k} cannot be expanded"),
            CycleError::PeckNotPositive => write!(f, "the peck depth is no longer positive"),
            CycleError::TooManyPecks => write!(f, "the peck count exceeds its limit"),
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

const BIT_FEED_OUT: u32 = 1;
const BIT_SPINDLE_STOP: u32 = 2;
const BIT_ORIENT_SHIFT: u32 = 4;
const BIT_SYNC: u32 = 8;
const BIT_LEFT: u32 = 0x10;
const BIT_RIGHT: u32 = 0x20;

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
        let probing = (27..=73).contains(&k) && k != kind::PROBING_CIRCULAR_HOLE;
        if probing {
            return Ok(());
        }
        if !matches!(k, 1..=18 | 22..=26 | kind::PROBING_CIRCULAR_HOLE) {
            return Err(CycleError::NotAHoleCycle(k));
        }
        let tilted = cycle.tilted();
        for pt in &cycle.points {
            let hole = Hole {
                cycle,
                point: pt.position,
                axis: if tilted {
                    Some(pt.axis.unwrap_or([0.0, 0.0, 1.0]))
                } else {
                    None
                },
                flags: pt.flags,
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
}
