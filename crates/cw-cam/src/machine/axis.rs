//! `Axis`: one machine axis as a post sees it, with the range remapping rules.

use std::f64::consts::{PI, TAU};

use super::ScriptError;
use super::range::{Actuator, Range};

/// Partial-range test of the snap rule.
pub const SNAP_FULL_TURN_TOLERANCE: f64 = 3.5e-5;
/// Distance within which a value snaps to a bound of a partial range.
pub const SNAP_BOUND_TOLERANCE: f64 = 8.709e-6;

/// Rotation preference.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Preference {
    /// No preference (internal 0, reported 0).
    #[default]
    None,
    /// Positive (internal 1, reported +1).
    Positive,
    /// Negative (internal 2, reported −1).
    Negative,
}

impl Preference {
    /// The value `getPreference` reports.
    #[must_use]
    pub fn reported(self) -> i32 {
        match self {
            Preference::None => 0,
            Preference::Positive => 1,
            Preference::Negative => -1,
        }
    }

    /// From the reported value (0, 1, −1).
    #[must_use]
    pub fn from_reported(v: i32) -> Option<Preference> {
        Some(match v {
            0 => Preference::None,
            1 => Preference::Positive,
            -1 => Preference::Negative,
            _ => return None,
        })
    }
}

/// Reset mode of a rotary axis.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ResetMode {
    /// Never reset.
    #[default]
    Disabled,
    /// Before every operation.
    Operation,
    /// On rewind.
    Rewind,
    /// Before every operation and on rewind.
    Both,
}

/// A machine axis.
#[derive(Clone, Debug, PartialEq)]
pub struct Axis {
    /// Actuator (default rotational).
    pub actuator: Actuator,
    /// Table (true) or head (false) axis.
    pub table: bool,
    /// Normalised axis vector.
    pub vector: [f64; 3],
    /// Offset (pivot point), internal units.
    pub offset: [f64; 3],
    /// Coordinate 0 X/A, 1 Y/B, 2 Z/C; −1 unbound.
    pub coordinate: i32,
    /// Stored cyclic flag.
    pub cyclic: bool,
    /// Manual flag (default true).
    pub manual: bool,
    /// Range (default non-range).
    pub range: Range,
    /// Preference.
    pub preference: Preference,
    /// Resolution (0 = none).
    pub resolution: f64,
    /// Maximum feed.
    pub maximum_feed: f64,
    /// Rapid feed.
    pub rapid_feed: f64,
    /// Name.
    pub name: String,
    /// Machine part id.
    pub part_id: String,
    /// Reset mode.
    pub reset: ResetMode,
    /// Home position.
    pub home: Option<f64>,
    /// TCP enabled.
    pub tcp: bool,
}

fn normalize(v: [f64; 3]) -> [f64; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l == 0.0 {
        v
    } else {
        [v[0] / l, v[1] / l, v[2] / l]
    }
}

impl Axis {
    /// `Axis(table, axisVector, offset, coordinate[, range])` with the given actuator.
    #[must_use]
    pub fn new(
        actuator: Actuator,
        table: bool,
        vector: [f64; 3],
        offset: [f64; 3],
        coordinate: i32,
        range: Option<Range>,
    ) -> Self {
        let mut range = range.unwrap_or_default();
        range.actuator = actuator;
        Axis {
            actuator,
            table,
            vector: normalize(vector),
            offset,
            coordinate,
            cyclic: false,
            manual: true,
            range,
            preference: Preference::None,
            resolution: 0.0,
            maximum_feed: 0.0,
            rapid_feed: 0.0,
            name: String::new(),
            part_id: String::new(),
            reset: ResetMode::Disabled,
            home: None,
            tcp: true,
        }
    }

    /// A linear axis on a coordinate.
    #[must_use]
    pub fn linear(coordinate: i32, vector: [f64; 3], range: Option<Range>) -> Self {
        Axis::new(Actuator::Linear, false, vector, [0.0; 3], coordinate, range)
    }

    /// A rotary axis.
    #[must_use]
    pub fn rotary(table: bool, vector: [f64; 3], coordinate: i32, range: Option<Range>) -> Self {
        Axis::new(
            Actuator::Rotational,
            table,
            vector,
            [0.0; 3],
            coordinate,
            range,
        )
    }

    /// Effective axis: the vector for table axes, reversed for head axes.
    #[must_use]
    pub fn effective_axis(&self) -> [f64; 3] {
        let s = if self.table { 1.0 } else { -1.0 };
        [self.vector[0] * s, self.vector[1] * s, self.vector[2] * s]
    }

    /// Valid when the vector is non-zero, coordinate < 3, resolution, maximum feed and rapid
    /// feed are not negative.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.vector != [0.0; 3]
            && self.coordinate < 3
            && self.resolution >= 0.0
            && self.maximum_feed >= 0.0
            && self.rapid_feed >= 0.0
    }

    /// Description of the validity status.
    #[must_use]
    pub fn status_description(&self) -> &'static str {
        if self.vector == [0.0; 3] {
            "the axis vector is zero"
        } else if self.coordinate >= 3 {
            "the coordinate is out of range"
        } else if self.resolution < 0.0 {
            "the resolution is negative"
        } else if self.maximum_feed < 0.0 {
            "the maximum feed is negative"
        } else if self.rapid_feed < 0.0 {
            "the rapid feed is negative"
        } else {
            "valid"
        }
    }

    /// Locked when the range is set and min == max.
    #[must_use]
    pub fn is_locked(&self) -> bool {
        !self.range.is_non_range() && self.range.min == self.range.max
    }

    /// Enabled (valid and bound to a coordinate).
    #[must_use]
    pub fn is_enabled(&self) -> bool {
        self.is_valid() && self.coordinate >= 0
    }

    /// False when invalid or linear; true on a non-range; otherwise the stored flag.
    #[must_use]
    pub fn is_cyclic(&self) -> bool {
        if !self.is_valid() || self.actuator == Actuator::Linear {
            return false;
        }
        self.range.is_non_range() || self.cyclic
    }

    fn to_internal(&self, v: f64) -> f64 {
        self.range.units.to_internal(v, self.actuator)
    }

    /// True on a non-range, otherwise `range.isWithin` of the internal value.
    #[must_use]
    pub fn is_supported(&self, v: f64) -> bool {
        self.range.is_non_range() || self.range.within(self.to_internal(v))
    }

    /// Clamps to the range (unchanged on a non-range).
    #[must_use]
    pub fn clamp(&self, v: f64) -> f64 {
        if self.range.is_non_range() {
            return v;
        }
        let c = self.range.clamp(self.to_internal(v)).unwrap_or(v);
        self.range.units.to_external(c, self.actuator)
    }

    /// Rounds to the resolution (half away from zero), internal units.
    #[must_use]
    pub fn clamp_to_resolution(&self, v: f64) -> f64 {
        let v = self.to_internal(v);
        if self.resolution > 0.0 {
            (v / self.resolution).round() * self.resolution
        } else {
            v
        }
    }

    /// Distance to the resolution grid, internal units.
    #[must_use]
    pub fn resolution_error(&self, v: f64) -> f64 {
        let v = self.to_internal(v);
        if self.resolution > 0.0 {
            v - (v / self.resolution).round() * self.resolution
        } else {
            0.0
        }
    }

    fn require_rotary(&self) -> Result<(), ScriptError> {
        if !self.is_valid() {
            return Err(ScriptError::InvalidAxis);
        }
        if self.actuator != Actuator::Rotational {
            return Err(ScriptError::RotationalRequired);
        }
        Ok(())
    }

    fn apply_preference(&self, v: f64) -> f64 {
        match self.preference {
            Preference::Positive if v < 0.0 && self.is_supported(v + TAU) => v + TAU,
            Preference::Negative if v > 0.0 && self.is_supported(v - TAU) => v - TAU,
            _ => v,
        }
    }

    /// Wraps v by whole turns into the range, then applies the preference.
    ///
    /// # Errors
    /// Invalid or linear axis; a value that cannot be brought into the range.
    pub fn remap_to_range(&self, v: f64) -> Result<f64, ScriptError> {
        self.require_rotary()?;
        if self.is_locked() {
            return Ok(v);
        }
        let mut v = v;
        if !self.range.is_non_range() && !self.is_supported(v) {
            v = wrap(v, TAU, &self.range);
        }
        if !self.is_supported(v) {
            return Err(ScriptError::RotationNotPossible);
        }
        Ok(self.apply_preference(v))
    }

    /// As [`Axis::remap_to_range`] but returns v instead of failing.
    #[must_use]
    pub fn remap_to_range_no_exception(&self, v: f64) -> f64 {
        self.remap_to_range(v).unwrap_or(v)
    }

    /// Wraps v to within π of `current` when it is outside the range (no locked bypass), then
    /// the support check and the preference.
    ///
    /// # Errors
    /// Invalid or linear axis; an unsupported result.
    pub fn remap_to_range2(&self, v: f64, current: f64) -> Result<f64, ScriptError> {
        self.require_rotary()?;
        let mut v = v;
        if !self.range.is_non_range() && !self.is_supported(v) {
            v = raise_to(v, current - PI);
            v = lower_to(v, current + PI);
        }
        if !self.is_supported(v) {
            return Err(ScriptError::RotationNotPossible);
        }
        Ok(self.apply_preference(v))
    }

    /// Shifts v to within π of `current` when the range is set or the axis is cyclic; the
    /// shifted value when supported, otherwise the original.
    ///
    /// # Errors
    /// Invalid or linear axis.
    pub fn remap_to_range3(&self, v: f64, current: f64) -> Result<f64, ScriptError> {
        self.require_rotary()?;
        if self.range.is_non_range() && !self.is_cyclic() {
            return Ok(v);
        }
        let mut w = v;
        if w < current - PI {
            w = raise_to(w, current - PI);
        }
        if w > current + PI {
            w = lower_to(w, current + PI);
        }
        Ok(if self.is_supported(w) { w } else { v })
    }

    /// Remaps into the range, then shifts by whole turns into (−π, π] while staying in the
    /// range; snaps a result outside the range.
    ///
    /// # Errors
    /// As [`Axis::remap_to_range`].
    pub fn reduce(&self, v: f64) -> Result<f64, ScriptError> {
        let mut r = self.remap_to_range(v)?;
        let has_range = !self.range.is_non_range();
        while r > PI {
            if has_range && !self.range.within(r - TAU) {
                break;
            }
            r -= TAU;
        }
        while r <= -PI {
            if has_range && !self.range.within(r + TAU) {
                break;
            }
            r += TAU;
        }
        if has_range && !self.range.within(r) {
            r = snap(r, TAU, &self.range);
        }
        Ok(r)
    }
}

/// Adds whole turns until v ≥ bound (truncated turn count, then one more if still below).
fn raise_to(v: f64, bound: f64) -> f64 {
    let gap = bound - v;
    if gap <= 0.0 {
        return v;
    }
    let k = (gap / TAU).trunc() as i32;
    let mut w = v + f64::from(k) * TAU;
    if w < bound {
        w += TAU;
    }
    w
}

/// Subtracts whole turns until v ≤ bound.
fn lower_to(v: f64, bound: f64) -> f64 {
    let gap = v - bound;
    if gap <= 0.0 {
        return v;
    }
    let k = (gap / TAU).trunc() as i32;
    let mut w = v - f64::from(k) * TAU;
    if w > bound {
        w -= TAU;
    }
    w
}

/// Wrap rule W: shift v by whole periods into the range, snapping when it still falls outside.
#[must_use]
pub fn wrap(v: f64, period: f64, range: &Range) -> f64 {
    if range.is_non_range() {
        return v;
    }
    let (min, max) = (range.min, range.max);
    let mut k = 0.0;
    while max < v + k * period - RANGE_TOL {
        k -= 1.0;
    }
    while v + k * period + RANGE_TOL < min {
        k += 1.0;
    }
    let w = v + k * period;
    if range.within(w) {
        w
    } else {
        snap(w, period, range)
    }
}

const RANGE_TOL: f64 = super::range::RANGE_TOLERANCE;

/// Snap rule S.
#[must_use]
pub fn snap(w: f64, period: f64, range: &Range) -> f64 {
    let (min, max) = (range.min, range.max);
    if period - (max - min) > SNAP_FULL_TURN_TOLERANCE {
        if (w - min).abs() <= SNAP_BOUND_TOLERANCE {
            min
        } else if (w - max).abs() <= SNAP_BOUND_TOLERANCE {
            max
        } else {
            w
        }
    } else if w - max < min - w {
        max
    } else {
        min
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn deg(d: f64) -> f64 {
        d.to_radians()
    }

    fn rot(min: f64, max: f64) -> Axis {
        Axis::rotary(
            true,
            [1.0, 0.0, 0.0],
            0,
            Some(Range::new(deg(min), deg(max), Actuator::Rotational)),
        )
    }

    #[test]
    fn effective_axis_and_validity() {
        let head = Axis::rotary(false, [0.0, 0.0, 2.0], 2, None);
        assert_eq!(head.vector, [0.0, 0.0, 1.0]);
        assert_eq!(head.effective_axis(), [0.0, 0.0, -1.0]);
        assert!(head.is_cyclic());
        let mut bad = head.clone();
        bad.resolution = -1.0;
        assert!(!bad.is_valid());
        assert_eq!(bad.remap_to_range(1.0), Err(ScriptError::InvalidAxis));
        let lin = Axis::linear(0, [1.0, 0.0, 0.0], None);
        assert_eq!(
            lin.remap_to_range(1.0),
            Err(ScriptError::RotationalRequired)
        );
        assert_eq!(lin.remap_to_range_no_exception(1.0), 1.0);
        assert!(!lin.is_cyclic());
    }

    #[test]
    fn remap_wraps_and_applies_preference() {
        let a = rot(-120.0, 120.0);
        assert!((a.remap_to_range(deg(350.0)).unwrap() - deg(-10.0)).abs() < 1e-12);
        assert_eq!(
            a.remap_to_range(deg(180.0)),
            Err(ScriptError::RotationNotPossible)
        );
        let mut c = rot(-360.0, 360.0);
        c.preference = Preference::Positive;
        assert!((c.remap_to_range(deg(-10.0)).unwrap() - deg(350.0)).abs() < 1e-12);
        c.preference = Preference::Negative;
        assert!((c.remap_to_range(deg(10.0)).unwrap() - deg(-350.0)).abs() < 1e-12);
        let locked = rot(30.0, 30.0);
        assert_eq!(locked.remap_to_range(5.0).unwrap(), 5.0);
        assert!(locked.remap_to_range2(5.0, 0.0).is_err());
    }

    #[test]
    fn snap_rules() {
        let full = Range::new(0.0, TAU, Actuator::Rotational);
        // Just above max (just above min modulo one turn) snaps to min; just below min to max.
        assert_eq!(snap(TAU + 1e-3, TAU, &full), 0.0);
        assert_eq!(snap(-1e-3, TAU, &full), TAU);
        let part = Range::new(0.0, 1.0, Actuator::Rotational);
        assert_eq!(snap(1.0 + 8e-6, TAU, &part), 1.0);
        assert_eq!(snap(1.0 + 9e-6, TAU, &part), 1.0 + 9e-6);
        assert_eq!(wrap(5.0, TAU, &Range::default()), 5.0);
    }

    #[test]
    fn remap2_and_remap3_follow_current() {
        let a = rot(-720.0, 720.0);
        // Already supported: unchanged by remap2.
        assert_eq!(a.remap_to_range2(deg(300.0), 0.0).unwrap(), deg(300.0));
        let b = rot(-180.0, 180.0);
        let r = b.remap_to_range2(deg(400.0), 0.0).unwrap();
        assert!((r - deg(40.0)).abs() < 1e-12);
        // 200 degrees is already within pi of 170 degrees, so it stays and is refused.
        assert_eq!(
            b.remap_to_range2(deg(200.0), deg(170.0)),
            Err(ScriptError::RotationNotPossible)
        );
        let c = rot(-720.0, 720.0);
        let r3 = c.remap_to_range3(deg(350.0), 0.0).unwrap();
        assert!((r3 - deg(-10.0)).abs() < 1e-12);
        let free = Axis::rotary(true, [0.0, 0.0, 1.0], 2, None);
        let r3 = free.remap_to_range3(deg(-350.0), deg(720.0)).unwrap();
        assert!((r3 - deg(730.0)).abs() < 1e-9);
    }

    #[test]
    fn reduce_into_half_open_interval() {
        let free = Axis::rotary(true, [0.0, 0.0, 1.0], 2, None);
        assert!((free.reduce(deg(540.0)).unwrap() - PI).abs() < 1e-12);
        assert!((free.reduce(-PI).unwrap() - PI).abs() < 1e-12);
        let pos = rot(0.0, 360.0);
        assert!((pos.reduce(deg(270.0)).unwrap() - deg(270.0)).abs() < 1e-12);
    }

    #[test]
    fn resolution() {
        let mut a = rot(-360.0, 360.0);
        a.resolution = 0.001;
        assert!((a.clamp_to_resolution(0.0125) - 0.013).abs() < 1e-15);
        assert!((a.resolution_error(0.0125) - (0.0125 - 0.013)).abs() < 1e-15);
        a.resolution = 0.0;
        assert_eq!(a.resolution_error(0.0125), 0.0);
        assert_eq!(a.clamp(deg(400.0)), deg(360.0));
    }
}
