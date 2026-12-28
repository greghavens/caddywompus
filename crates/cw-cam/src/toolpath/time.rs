//! Machining time (`CAM.getMachiningTime`, `MachiningTime`).

use super::Toolpath;

/// Machining-time options: feed ratio, rapid feed (mm/min) and tool change time (s).
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct MachiningTimeOptions {
    /// Feed ratio (1 = programmed feed).
    pub feed_ratio: f64,
    /// Rapid feed (mm/min).
    pub rapid_feed: f64,
    /// Tool change time (s).
    pub tool_change_time: f64,
}

/// Default rapid feed.
pub const DEFAULT_RAPID_FEED: f64 = 30000.0;
/// Default feed ratio.
pub const DEFAULT_FEED_RATIO: f64 = 1.0;
/// Default tool change time.
pub const DEFAULT_TOOL_CHANGE_TIME: f64 = 15.0;

impl Default for MachiningTimeOptions {
    fn default() -> Self {
        MachiningTimeOptions {
            feed_ratio: DEFAULT_FEED_RATIO,
            rapid_feed: DEFAULT_RAPID_FEED,
            tool_change_time: DEFAULT_TOOL_CHANGE_TIME,
        }
    }
}

/// The result: distances in cm, times in s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MachiningTime {
    /// Feed distance.
    pub feed_distance: f64,
    /// Feed time.
    pub total_feed_time: f64,
    /// Rapid distance.
    pub rapid_distance: f64,
    /// Rapid time.
    pub total_rapid_time: f64,
    /// Number of tool changes.
    pub tool_change_count: u32,
    /// Tool change time.
    pub total_tool_change_time: f64,
    /// Total.
    pub machining_time: f64,
}

/// One operation's contribution: its tool, its toolpath and how many pattern instances it has.
#[derive(Clone, Copy, Debug)]
pub struct TimedOperation<'a> {
    /// Tool number (`None` when no tool).
    pub tool: Option<i32>,
    /// Toolpath.
    pub toolpath: &'a Toolpath,
    /// Pattern instances (1 when not patterned).
    pub instances: u32,
}

/// Sums distances and times over operations in order, each counted `instances` times. A tool
/// change is counted when an operation's tool number differs from the previous one's; the
/// first tool load is not a change, and two tools sharing a number are no change. Each time
/// term is 0 when its divisor (feed ratio, rapid feed) is not positive.
#[must_use]
pub fn calculate(ops: &[TimedOperation<'_>], opts: &MachiningTimeOptions) -> MachiningTime {
    let mut r = MachiningTime::default();
    let mut previous: Option<i32> = None;
    for op in ops {
        let n = f64::from(op.instances.max(1));
        let (f, rd) = op.toolpath.distances();
        r.feed_distance += f * n;
        r.rapid_distance += rd * n;
        r.total_feed_time += op.toolpath.feed_time(opts.feed_ratio) * n;
        if let Some(t) = op.tool {
            if previous.is_some_and(|p| p != t) {
                r.tool_change_count += 1;
            }
            previous = Some(t);
        }
    }
    if opts.rapid_feed > 0.0 {
        r.total_rapid_time = r.rapid_distance * 10.0 / opts.rapid_feed * 60.0;
    }
    r.total_tool_change_time = f64::from(r.tool_change_count) * opts.tool_change_time;
    r.machining_time = r.total_feed_time + r.total_rapid_time + r.total_tool_change_time;
    r
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::toolpath::{Move, MoveKind, movement};

    fn path(feed_len: f64, rapid_len: f64) -> Toolpath {
        Toolpath {
            start: [0.0; 3],
            moves: vec![
                Move {
                    kind: MoveKind::Rapid,
                    target: [rapid_len, 0.0, 0.0],
                    tool_axis: [0.0, 0.0, 1.0],
                    feed: 0.0,
                    movement: movement::RAPID,
                },
                Move {
                    kind: MoveKind::Linear,
                    target: [rapid_len + feed_len, 0.0, 0.0],
                    tool_axis: [0.0, 0.0, 1.0],
                    feed: 600.0,
                    movement: movement::CUTTING,
                },
            ],
            ..Toolpath::default()
        }
    }

    #[test]
    fn sums_times() {
        let a = path(10.0, 50.0);
        let b = path(5.0, 0.0);
        let ops = [
            TimedOperation {
                tool: Some(1),
                toolpath: &a,
                instances: 1,
            },
            TimedOperation {
                tool: Some(1),
                toolpath: &b,
                instances: 2,
            },
            TimedOperation {
                tool: Some(2),
                toolpath: &b,
                instances: 1,
            },
        ];
        let t = calculate(&ops, &MachiningTimeOptions::default());
        assert_eq!(t.feed_distance, 25.0);
        assert_eq!(t.rapid_distance, 50.0);
        // 250 mm at 600 mm/min = 25 s.
        assert!((t.total_feed_time - 25.0).abs() < 1e-9);
        // 500 mm at 30000 mm/min = 1 s.
        assert!((t.total_rapid_time - 1.0).abs() < 1e-12);
        assert_eq!(t.tool_change_count, 1);
        assert_eq!(t.total_tool_change_time, 15.0);
        assert!((t.machining_time - 41.0).abs() < 1e-9);
    }

    #[test]
    fn same_number_is_no_change_and_non_positive_divisors_give_zero() {
        let a = path(10.0, 50.0);
        let ops = [
            TimedOperation {
                tool: Some(3),
                toolpath: &a,
                instances: 1,
            },
            TimedOperation {
                tool: Some(3),
                toolpath: &a,
                instances: 1,
            },
        ];
        let opts = MachiningTimeOptions {
            feed_ratio: 0.0,
            rapid_feed: -1.0,
            tool_change_time: 15.0,
        };
        let t = calculate(&ops, &opts);
        assert_eq!(t.tool_change_count, 0);
        assert_eq!(t.total_feed_time, 0.0);
        assert_eq!(t.total_rapid_time, 0.0);
        assert_eq!(t.machining_time, 0.0);
    }
}
