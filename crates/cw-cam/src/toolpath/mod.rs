//! Toolpaths: motion data, the simplified generators per strategy family, and the machining
//! time calculation.
//!
//! The generators produce valid, collision-free-by-construction paths over the stock and the
//! selected contours (facing rasters, contour offsets, pocket offset rings, drill cycles,
//! Z-level roughing and finishing, turning passes, jet profiles, probe touches). They are not
//! production-grade toolpath kernels: the API observables (a toolpath exists, its moves, feeds,
//! distances and times, validity) follow from them.

pub mod cycle;
pub mod face;
pub mod generate;
pub mod slicer;
pub mod time;

use cw_math::{BoundingBox3, Point3};

/// Post `MOVEMENT_*` numbering.
pub mod movement {
    /// Rapid.
    pub const RAPID: u32 = 0;
    /// Lead-in.
    pub const LEAD_IN: u32 = 1;
    /// Cutting.
    pub const CUTTING: u32 = 2;
    /// Lead-out.
    pub const LEAD_OUT: u32 = 3;
    /// Linking transition.
    pub const LINK_TRANSITION: u32 = 4;
    /// Direct link.
    pub const LINK_DIRECT: u32 = 5;
    /// Helical ramp.
    pub const RAMP_HELIX: u32 = 6;
    /// Profile ramp.
    pub const RAMP_PROFILE: u32 = 7;
    /// Zig-zag ramp.
    pub const RAMP_ZIG_ZAG: u32 = 8;
    /// Ramp.
    pub const RAMP: u32 = 9;
    /// Plunge.
    pub const PLUNGE: u32 = 10;
    /// Predrill.
    pub const PREDRILL: u32 = 11;
    /// Extended.
    pub const EXTENDED: u32 = 12;
    /// Reduced.
    pub const REDUCED: u32 = 13;
    /// Finish cutting.
    pub const FINISH_CUTTING: u32 = 14;
    /// High feed.
    pub const HIGH_FEED: u32 = 15;
    /// Depositing.
    pub const DEPOSITING: u32 = 16;
    /// Connection.
    pub const CONNECTION: u32 = 17;
    /// Drill breakthrough.
    pub const DRILL_BREAKTHROUGH: u32 = 18;
    /// Gun drill positioning.
    pub const GUN_DRILL_POSITIONING: u32 = 19;
}

/// Kind of a move.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MoveKind {
    /// Rapid traverse.
    Rapid,
    /// Linear feed move.
    Linear,
    /// Circular move in the XY plane about a centre (clockwise when `clockwise`).
    Arc {
        /// Centre.
        center: [f64; 3],
        /// Direction.
        clockwise: bool,
    },
}

/// One move of a toolpath. Positions in cm, feed in mm/min.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Move {
    /// Kind.
    pub kind: MoveKind,
    /// End point.
    pub target: [f64; 3],
    /// Tool axis.
    pub tool_axis: [f64; 3],
    /// Feed (0 for rapids).
    pub feed: f64,
    /// `MOVEMENT_*` value.
    pub movement: u32,
}

/// A drilling cycle at one hole (kept as a cycle for the post, expanded for distances).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cycle {
    /// Hole position at its top.
    pub position: [f64; 3],
    /// Depth below the top (cm).
    pub depth: f64,
    /// Peck increment (0 = none).
    pub peck: f64,
    /// Retract height above the top.
    pub retract: f64,
}

/// A generated toolpath.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Toolpath {
    /// Start position (before the first move).
    pub start: [f64; 3],
    /// Moves in order.
    pub moves: Vec<Move>,
    /// Drill cycles (their motions are also expanded into `moves`).
    pub cycles: Vec<Cycle>,
    /// Spindle speed (rpm).
    pub spindle_speed: f64,
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Length of a move from `from` (arcs measured along the helix).
#[must_use]
pub fn move_length(from: [f64; 3], m: &Move) -> f64 {
    match m.kind {
        MoveKind::Rapid | MoveKind::Linear => dist(from, m.target),
        MoveKind::Arc { center, clockwise } => {
            let r0 = (from[0] - center[0]).hypot(from[1] - center[1]);
            let r1 = (m.target[0] - center[0]).hypot(m.target[1] - center[1]);
            let a0 = (from[1] - center[1]).atan2(from[0] - center[0]);
            let a1 = (m.target[1] - center[1]).atan2(m.target[0] - center[0]);
            let mut sweep = if clockwise { a0 - a1 } else { a1 - a0 };
            while sweep <= 0.0 {
                sweep += std::f64::consts::TAU;
            }
            let planar = sweep * (r0 + r1) / 2.0;
            planar.hypot(m.target[2] - from[2])
        }
    }
}

impl Toolpath {
    /// Total feed distance (cm).
    #[must_use]
    pub fn feed_distance(&self) -> f64 {
        self.distances().0
    }

    /// Total rapid distance (cm).
    #[must_use]
    pub fn rapid_distance(&self) -> f64 {
        self.distances().1
    }

    /// (feed distance, rapid distance).
    #[must_use]
    pub fn distances(&self) -> (f64, f64) {
        let mut p = self.start;
        let (mut f, mut r) = (0.0, 0.0);
        for m in &self.moves {
            let l = move_length(p, m);
            if m.kind == MoveKind::Rapid {
                r += l;
            } else {
                f += l;
            }
            p = m.target;
        }
        (f, r)
    }

    /// Feed time (s) with every feed scaled by `feed_ratio`.
    #[must_use]
    pub fn feed_time(&self, feed_ratio: f64) -> f64 {
        let mut p = self.start;
        let mut t = 0.0;
        for m in &self.moves {
            let l = move_length(p, m);
            if m.kind != MoveKind::Rapid && m.feed > 0.0 && feed_ratio > 0.0 {
                // cm / (mm/min) → minutes ×10 → seconds ×60.
                t += l * 10.0 / (m.feed * feed_ratio) * 60.0;
            }
            p = m.target;
        }
        t
    }

    /// Bounding box of every position.
    #[must_use]
    pub fn bounding_box(&self) -> Option<BoundingBox3> {
        let mut it = std::iter::once(self.start).chain(self.moves.iter().map(|m| m.target));
        let first = it.next()?;
        let p = |a: [f64; 3]| Point3::new(a[0], a[1], a[2]);
        let mut b = BoundingBox3::new(p(first), p(first));
        for q in it {
            b.combine(&BoundingBox3::new(p(q), p(q)));
        }
        Some(b)
    }

    /// True when there are no moves.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.moves.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mv(kind: MoveKind, t: [f64; 3], feed: f64) -> Move {
        Move {
            kind,
            target: t,
            tool_axis: [0.0, 0.0, 1.0],
            feed,
            movement: movement::CUTTING,
        }
    }

    #[test]
    fn distances_and_feed_time() {
        let tp = Toolpath {
            start: [0.0, 0.0, 5.0],
            moves: vec![
                mv(MoveKind::Rapid, [0.0, 0.0, 1.0], 0.0),
                mv(MoveKind::Linear, [10.0, 0.0, 1.0], 1000.0),
                mv(
                    MoveKind::Arc {
                        center: [10.0, 1.0, 1.0],
                        clockwise: false,
                    },
                    [10.0, 2.0, 1.0],
                    1000.0,
                ),
            ],
            ..Toolpath::default()
        };
        let (f, r) = tp.distances();
        assert_eq!(r, 4.0);
        assert!((f - (10.0 + std::f64::consts::PI)).abs() < 1e-12);
        // 13.14 cm = 131.4 mm at 1000 mm/min = 7.88 s.
        assert!((tp.feed_time(1.0) - f * 10.0 / 1000.0 * 60.0).abs() < 1e-12);
        assert!((tp.feed_time(0.5) - 2.0 * tp.feed_time(1.0)).abs() < 1e-9);
        let b = tp.bounding_box().unwrap();
        assert_eq!(b.max.x, 10.0);
        assert_eq!(b.max.z, 5.0);
    }
}
