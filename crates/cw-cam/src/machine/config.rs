//! `MachineConfiguration`: three linear and up to three rotary axes, with the orientation
//! algorithms a post uses (supported directions, inverse kinematics, preferences, remapping).
//!
//! Forward kinematics rotates the spindle axis by the effective rotary axes in U, V, W order
//! (U applied first). The original's exact composition and the full branch structure of its
//! inverse kinematics are open (UNCERTAIN.md items 20 and 21); the inverse here is the exact
//! inverse of this forward map.

use std::f64::consts::{PI, TAU};

use super::ScriptError;
use super::axis::{Axis, Preference, wrap};
use super::range::Actuator;

/// Direction coincidence for `isDirectionSupported` and `preserveRotaryAtZero`'s check.
pub const DIRECTION_TOLERANCE: f64 = 0.9999999;
/// Parallel test of `preserveRotaryAtZero`.
pub const PARALLEL_TOLERANCE: f64 = 0.99999999;
/// Perpendicular test of `getPreferredABC`.
pub const PERPENDICULAR_TOLERANCE: f64 = 1e-9;
/// Tolerance of `getPreferenceWeight`.
pub const PREFERENCE_WEIGHT_TOLERANCE: f64 = 1e-4;
/// Zero threshold of `getAxisDelta`.
pub const AXIS_DELTA_ZERO: f64 = 1e-5;
/// Maximum number of aggregate W steps.
pub const MAX_AGGREGATE_STEPS: f64 = 1002.0;

type V3 = [f64; 3];

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

fn unit(a: V3) -> V3 {
    let l = norm(a);
    if l == 0.0 { a } else { scale(a, 1.0 / l) }
}

/// Rotates `v` about the unit axis `e` by `angle` (right-handed).
#[must_use]
pub fn rotate(v: V3, e: V3, angle: f64) -> V3 {
    let (s, c) = angle.sin_cos();
    add(
        add(scale(v, c), scale(cross(e, v), s)),
        scale(e, dot(e, v) * (1.0 - c)),
    )
}

/// Signed angle about `e` from `p` to `q` (0 when either projection vanishes).
fn signed_angle(e: V3, p: V3, q: V3) -> f64 {
    let pp = sub(p, scale(e, dot(p, e)));
    let qq = sub(q, scale(e, dot(q, e)));
    if norm(pp) < 1e-12 || norm(qq) < 1e-12 {
        return 0.0;
    }
    dot(e, cross(pp, qq)).atan2(dot(pp, qq))
}

/// A post machine configuration.
#[derive(Clone, Debug, PartialEq)]
pub struct MachineConfiguration {
    /// Vendor.
    pub vendor: String,
    /// Model.
    pub model: String,
    /// Description.
    pub description: String,
    /// Linear axes X, Y, Z (by coordinate).
    pub linear: [Option<Axis>; 3],
    /// Rotary axes U, V, W.
    pub rotary: [Option<Axis>; 3],
    /// Spindle axis.
    pub spindle_axis: V3,
    /// Maximum spindle speed (rpm).
    pub maximum_spindle_speed: f64,
    /// Number of tools.
    pub number_of_tools: u32,
    /// Has a tool changer.
    pub tool_changer: bool,
    /// Supports tool preload.
    pub tool_preload: bool,
    /// Width, depth, height (internal units) and weight.
    pub dimensions: [f64; 4],
    /// Machining-time feed ratio.
    pub feedrate_ratio: f64,
    /// Machining-time tool change time (s).
    pub tool_change_time: f64,
    /// Retract on indexing.
    pub retract_on_indexing: bool,
    /// Shortest angular rotation.
    pub shortest_angular_rotation: bool,
    /// Coolant names.
    pub coolants: Vec<String>,
}

impl Default for MachineConfiguration {
    /// `initialize()`: X, Y, Z linear axes on coordinates 0, 1, 2 and no rotary axes.
    fn default() -> Self {
        let lin = |c: i32| {
            let mut v = [0.0; 3];
            v[c as usize] = 1.0;
            Some(Axis::linear(c, v, None))
        };
        MachineConfiguration {
            vendor: String::new(),
            model: String::new(),
            description: String::new(),
            linear: [lin(0), lin(1), lin(2)],
            rotary: [None, None, None],
            spindle_axis: [0.0, 0.0, 1.0],
            maximum_spindle_speed: 0.0,
            number_of_tools: 0,
            tool_changer: false,
            tool_preload: false,
            dimensions: [0.0; 4],
            feedrate_ratio: 1.0,
            tool_change_time: 15.0,
            retract_on_indexing: false,
            shortest_angular_rotation: false,
            coolants: Vec::new(),
        }
    }
}

impl MachineConfiguration {
    /// A configuration with no axes at all (for building from definitions).
    #[must_use]
    pub fn empty() -> Self {
        MachineConfiguration {
            linear: [None, None, None],
            ..MachineConfiguration::default()
        }
    }

    fn axis_count(&self) -> usize {
        self.linear.iter().flatten().count() + self.rotary.iter().flatten().count()
    }

    /// Adds an axis: a linear one takes its coordinate's slot, a rotary one the first free U,
    /// V, W slot.
    ///
    /// # Errors
    /// Invalid axis, more than five axes already, duplicate linear coordinate or a coordinate
    /// outside 0-2, a fourth rotary axis.
    pub fn add_axis(&mut self, axis: Axis) -> Result<(), ScriptError> {
        if !axis.is_valid() {
            return Err(ScriptError::AxisInvalid(axis.status_description().to_string()));
        }
        if self.axis_count() > 5 {
            return Err(ScriptError::TooManyAxes);
        }
        match axis.actuator {
            Actuator::Linear => {
                if !(0..3).contains(&axis.coordinate) {
                    return Err(ScriptError::InvalidCoordinate);
                }
                let slot = &mut self.linear[axis.coordinate as usize];
                if slot.is_some() {
                    return Err(ScriptError::AxisAlreadyAdded);
                }
                *slot = Some(axis);
            }
            Actuator::Rotational => {
                let slot = self
                    .rotary
                    .iter_mut()
                    .find(|s| s.is_none())
                    .ok_or(ScriptError::TooManyAxes)?;
                *slot = Some(axis);
            }
        }
        Ok(())
    }

    /// Enabled rotary axes in U, V, W order.
    fn enabled_rotary(&self) -> Vec<&Axis> {
        self.rotary
            .iter()
            .flatten()
            .filter(|a| a.is_enabled())
            .collect()
    }

    /// Number of enabled rotary axes.
    #[must_use]
    pub fn rotary_count(&self) -> usize {
        self.enabled_rotary().len()
    }

    /// True when each enabled rotary axis is cyclic or supports its coordinate of abc.
    #[must_use]
    pub fn is_abc_supported(&self, abc: V3) -> bool {
        self.enabled_rotary()
            .iter()
            .all(|a| a.is_cyclic() || a.is_supported(abc[a.coordinate as usize]))
    }

    /// Forward kinematics: the spindle axis rotated by U, then V, then W.
    #[must_use]
    pub fn get_direction(&self, abc: V3) -> V3 {
        let mut d = unit(self.spindle_axis);
        for a in self.enabled_rotary() {
            d = rotate(d, a.effective_axis(), abc[a.coordinate as usize]);
        }
        d
    }

    /// True when d is the spindle axis, or reachable by the rotary axes with the first solution
    /// supported.
    #[must_use]
    pub fn is_direction_supported(&self, d: V3) -> bool {
        let d = unit(d);
        if dot(d, unit(self.spindle_axis)) >= DIRECTION_TOLERANCE {
            return true;
        }
        let n = self.rotary_count();
        if !(1..=3).contains(&n) {
            return false;
        }
        match self.get_abc_by_direction_both(d) {
            Ok((first, _)) => self.is_abc_supported(first),
            Err(_) => false,
        }
    }

    fn validate_for_ik(&self) -> Result<Vec<&Axis>, ScriptError> {
        let axes = self.enabled_rotary();
        if axes.is_empty() {
            return Err(ScriptError::ConfigurationNotSupported);
        }
        if axes.iter().any(|a| a.actuator != Actuator::Rotational) {
            return Err(ScriptError::ConfigurationNotSupported);
        }
        Ok(axes)
    }

    /// Both inverse-kinematics solutions for direction d (one or two rotary axes, or three with
    /// an aggregate W searched in resolution steps). Each angle is wrapped into its axis range;
    /// the first solution has the smaller-magnitude first angle.
    ///
    /// # Errors
    /// Unsupported configuration, too many aggregate steps, or an unreachable direction.
    pub fn get_abc_by_direction_both(&self, d: V3) -> Result<(V3, V3), ScriptError> {
        let axes = self.validate_for_ik()?;
        let d = unit(d);
        let s = unit(self.spindle_axis);
        let pack = |angles: &[f64]| -> V3 {
            let mut abc = [0.0; 3];
            for (a, v) in axes.iter().zip(angles) {
                abc[a.coordinate as usize] = wrap(*v, TAU, &a.range);
            }
            abc
        };
        let order = |x: V3, y: V3| -> (V3, V3) {
            let c = axes[0].coordinate as usize;
            if y[c].abs() < x[c].abs() { (y, x) } else { (x, y) }
        };
        match axes.len() {
            1 => {
                let e = axes[0].effective_axis();
                if (dot(d, e) - dot(s, e)).abs() > 1e-6 {
                    return Err(ScriptError::DirectionNotSupported);
                }
                let a = signed_angle(e, s, d);
                let abc = pack(&[a]);
                Ok((abc, abc))
            }
            2 => {
                let (s1, s2) = solve_two(s, d, axes[0].effective_axis(), axes[1].effective_axis())?;
                Ok(order(pack(&s1), pack(&s2)))
            }
            _ => {
                let w = axes[2];
                if w.range.is_non_range() || w.resolution <= 0.0 {
                    return Err(ScriptError::ConfigurationNotSupported);
                }
                let steps = (w.range.max - w.range.min) / w.resolution;
                if steps > MAX_AGGREGATE_STEPS {
                    return Err(ScriptError::TooManyAggregateSteps);
                }
                let mut k = 0.0;
                while k <= steps.floor() {
                    let wv = w.range.min + k * w.resolution;
                    let target = rotate(d, w.effective_axis(), -wv);
                    if let Ok((s1, s2)) =
                        solve_two(s, target, axes[0].effective_axis(), axes[1].effective_axis())
                    {
                        let a = pack(&[s1[0], s1[1], wv]);
                        let b = pack(&[s2[0], s2[1], wv]);
                        let (a, b) = order(a, b);
                        if self.is_abc_supported(a) {
                            return Ok((a, b));
                        }
                    }
                    k += 1.0;
                }
                Err(ScriptError::DirectionNotSupported)
            }
        }
    }

    /// The first IK solution for direction d.
    ///
    /// # Errors
    /// As [`MachineConfiguration::get_abc_by_direction_both`].
    pub fn get_abc_by_direction(&self, d: V3) -> Result<V3, ScriptError> {
        Ok(self.get_abc_by_direction_both(d)?.0)
    }

    /// The IK solution that is not `abc` (the farther of the two from it).
    ///
    /// # Errors
    /// As [`MachineConfiguration::get_abc_by_direction_both`].
    pub fn get_other_abc_by_direction(&self, abc: V3) -> Result<V3, ScriptError> {
        let (a, b) = self.get_abc_by_direction_both(self.get_direction(abc))?;
        Ok(if dist(a, abc) >= dist(b, abc) { a } else { b })
    }

    /// Score: +1 per selected enabled rotary axis whose value agrees with its preference (value ×
    /// preference ≥ −1e-4) and is supported, −1 otherwise. `which` is a coordinate or 3 for all.
    #[must_use]
    pub fn get_preference_weight(&self, abc: V3, which: i32) -> i32 {
        let mut w = 0;
        for a in self.enabled_rotary() {
            if which != 3 && which != a.coordinate {
                continue;
            }
            let v = abc[a.coordinate as usize];
            let p = f64::from(a.preference.reported());
            if v * p >= -PREFERENCE_WEIGHT_TOLERANCE && a.is_supported(v) {
                w += 1;
            } else {
                w -= 1;
            }
        }
        w
    }

    /// Applies `remapToRange` to each enabled rotary axis.
    ///
    /// # Errors
    /// The first axis that cannot remap its value.
    pub fn remap_abc(&self, abc: V3) -> Result<V3, ScriptError> {
        let mut out = abc;
        for a in self.enabled_rotary() {
            let c = a.coordinate as usize;
            out[c] = a.remap_to_range(abc[c])?;
        }
        Ok(out)
    }

    /// Shifts each enabled rotary angle by whole turns to within π of `current`.
    #[must_use]
    pub fn remap_to_abc(&self, abc: V3, current: V3) -> V3 {
        let mut out = abc;
        for a in self.enabled_rotary() {
            let c = a.coordinate as usize;
            let mut v = abc[c];
            let lo = current[c] - PI;
            if v < lo {
                let k = ((lo - v) / TAU).trunc();
                v += k * TAU;
                if v < lo {
                    v += TAU;
                }
            }
            let hi = current[c] + PI;
            if v > hi {
                let k = ((v - hi) / TAU).trunc();
                v -= k * TAU;
                if v > hi {
                    v -= TAU;
                }
            }
            out[c] = v;
        }
        out
    }

    /// Of both IK solutions for `getDirection(abc)`, each remapped near `current`, the one
    /// closer to `current` (ties give the first).
    ///
    /// # Errors
    /// As [`MachineConfiguration::get_abc_by_direction_both`].
    pub fn get_closest_abc(&self, abc: V3, current: V3) -> Result<V3, ScriptError> {
        let (a, b) = self.get_abc_by_direction_both(self.get_direction(abc))?;
        let a = self.remap_to_abc(a, current);
        let b = self.remap_to_abc(b, current);
        Ok(if dist(b, current) < dist(a, current) { b } else { a })
    }

    /// Applies the axis preferences of a two-rotary-axis machine with perpendicular axes.
    ///
    /// # Errors
    /// As [`MachineConfiguration::get_abc_by_direction_both`].
    pub fn get_preferred_abc(&self, abc: V3) -> Result<V3, ScriptError> {
        let axes = self.enabled_rotary();
        let (Some(u), Some(v)) = (self.rotary[0].as_ref(), self.rotary[1].as_ref()) else {
            return Ok(abc);
        };
        if axes.len() != 2
            || self.rotary[2].as_ref().is_some_and(Axis::is_enabled)
            || (u.preference == Preference::None && v.preference == Preference::None)
            || dot(u.effective_axis(), v.effective_axis()).abs() > PERPENDICULAR_TOLERANCE
        {
            return Ok(abc);
        }
        let (cu, cv) = (u.coordinate as usize, v.coordinate as usize);
        let other = self.get_other_abc_by_direction(abc)?;
        let adjust = |axis: &Axis, val: f64, only_outside: bool| -> f64 {
            match axis.preference {
                Preference::Positive if val < 0.0 && axis.is_supported(val + TAU) => val + TAU,
                Preference::Negative if val > 0.0 && axis.is_supported(val - TAU) => val - TAU,
                Preference::None if !only_outside || !(-PI..=PI).contains(&val) => {
                    axis.reduce(val).unwrap_or(val)
                }
                _ => val,
            }
        };
        let switch = match u.preference {
            Preference::Negative => abc[cu] > 0.0 && other[cu] <= 0.0,
            Preference::Positive => abc[cu] < 0.0 && other[cu] >= 0.0,
            Preference::None => false,
        };
        let mut out = abc;
        if switch {
            out[cu] = other[cu];
            out[cv] = adjust(v, other[cv], false);
        } else {
            out[cv] = adjust(v, abc[cv], true);
        }
        Ok(out)
    }

    /// Keeps the V axis at its current value when the rotation axis is (anti)parallel to the
    /// direction, if the direction is still reached; otherwise returns abc.
    #[must_use]
    pub fn preserve_rotary_at_zero(&self, abc: V3, direction: V3, current: V3) -> V3 {
        let Some(v) = self.rotary[1].as_ref().filter(|a| a.is_enabled()) else {
            return abc;
        };
        let d = unit(direction);
        if dot(v.effective_axis(), d).abs() <= PARALLEL_TOLERANCE {
            return abc;
        }
        let mut out = abc;
        let c = v.coordinate as usize;
        out[c] = current[c];
        if dot(self.get_direction(out), d) >= DIRECTION_TOLERANCE {
            out
        } else {
            abc
        }
    }
}

fn dist(a: V3, b: V3) -> f64 {
    norm(sub(a, b))
}

/// Solves `d = R(e2, b) R(e1, a) s` for (a, b): both solutions.
fn solve_two(s: V3, d: V3, e1: V3, e2: V3) -> Result<([f64; 2], [f64; 2]), ScriptError> {
    let g = dot(e1, e2);
    let c1 = dot(s, e1);
    let c2 = dot(d, e2);
    let n = cross(e1, e2);
    let nn = dot(n, n);
    if nn < 1e-18 {
        return Err(ScriptError::ConfigurationNotSupported);
    }
    let alpha = (c1 - g * c2) / (1.0 - g * g);
    let beta = (c2 - g * c1) / (1.0 - g * g);
    let rest = 1.0 - (alpha * alpha + beta * beta + 2.0 * alpha * beta * g);
    if rest < -1e-9 {
        return Err(ScriptError::DirectionNotSupported);
    }
    let gamma = (rest.max(0.0) / nn).sqrt();
    let base = add(scale(e1, alpha), scale(e2, beta));
    let sol = |m: V3| [signed_angle(e1, s, m), signed_angle(e2, m, d)];
    Ok((sol(add(base, scale(n, gamma))), sol(sub(base, scale(n, gamma)))))
}

/// `getAxisDelta(from, to, mode)`.
#[must_use]
pub fn get_axis_delta(from: f64, to: f64, mode: i32) -> f64 {
    let mut delta = to - from;
    if delta.abs() < AXIS_DELTA_ZERO {
        delta = 0.0;
    }
    let inf = f64::INFINITY;
    match mode {
        2 => {
            if to < 0.0 {
                inf
            } else {
                0.0
            }
        }
        3 => {
            if to > 0.0 {
                inf
            } else {
                0.0
            }
        }
        4 => {
            if delta < 0.0 {
                inf
            } else {
                0.0
            }
        }
        5 => {
            if delta > 0.0 {
                inf
            } else {
                0.0
            }
        }
        _ => delta.abs(),
    }
}

/// `remapToClosest(reference, value, axis, mode)`.
#[must_use]
pub fn remap_to_closest(reference: f64, value: f64, axis: &Axis, mode: i32) -> f64 {
    let mut mode = mode;
    if mode == 0 {
        match axis.preference {
            Preference::None => return axis.remap_to_range_no_exception(value),
            Preference::Negative => mode = 3,
            Preference::Positive => mode = 2,
        }
    }
    let turns = (reference / TAU).trunc() - if reference < 0.0 { 1.0 } else { 0.0 };
    let mut v = value % TAU + turns * TAU;
    if v > reference + PI {
        v -= TAU;
    }
    if v < reference - PI {
        v += TAU;
    }
    match mode {
        2 => {
            while v < 0.0 {
                v += TAU;
            }
        }
        4 => {
            while v < reference {
                v += TAU;
            }
        }
        3 => {
            while v > 0.0 {
                v -= TAU;
            }
        }
        5 => {
            while v > reference {
                v -= TAU;
            }
        }
        _ => {}
    }
    let mut a = axis.clone();
    a.preference = Preference::None;
    a.remap_to_range_no_exception(v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::range::Range;

    fn table_ac() -> MachineConfiguration {
        let mut m = MachineConfiguration::default();
        m.add_axis(Axis::rotary(
            true,
            [1.0, 0.0, 0.0],
            0,
            Some(Range::new(-2.0, 2.0, Actuator::Rotational)),
        ))
        .unwrap();
        m.add_axis(Axis::rotary(true, [0.0, 0.0, 1.0], 2, None)).unwrap();
        m
    }

    #[test]
    fn add_axis_rules() {
        let mut m = MachineConfiguration::default();
        assert_eq!(
            m.add_axis(Axis::linear(0, [1.0, 0.0, 0.0], None)),
            Err(ScriptError::AxisAlreadyAdded)
        );
        assert_eq!(
            m.add_axis(Axis::linear(-1, [1.0, 0.0, 0.0], None)),
            Err(ScriptError::InvalidCoordinate)
        );
        assert!(matches!(
            m.add_axis(Axis::linear(0, [0.0; 3], None)),
            Err(ScriptError::AxisInvalid(_))
        ));
        for c in 0..3 {
            m.add_axis(Axis::rotary(true, [0.0, 0.0, 1.0], c, None)).unwrap();
        }
        assert_eq!(
            m.add_axis(Axis::rotary(true, [0.0, 0.0, 1.0], 0, None)),
            Err(ScriptError::TooManyAxes)
        );
    }

    #[test]
    fn ik_inverts_forward_kinematics() {
        let m = table_ac();
        for abc in [[0.3, 0.0, 1.2], [-1.0, 0.0, -2.5], [1.5, 0.0, 0.1]] {
            let d = m.get_direction(abc);
            let (a, b) = m.get_abc_by_direction_both(d).unwrap();
            for s in [a, b] {
                let back = m.get_direction(s);
                assert!(dot(back, d) > 1.0 - 1e-12, "{abc:?} -> {s:?}");
            }
            assert!(a[0].abs() <= b[0].abs());
            assert!(m.is_direction_supported(d));
        }
        assert!(m.is_direction_supported([0.0, 0.0, 1.0]));
        // Tilting beyond the A range is not supported.
        assert!(!m.is_direction_supported(m.get_direction([2.5, 0.0, 0.0])));
    }

    #[test]
    fn single_axis_ik() {
        let mut m = MachineConfiguration::default();
        m.add_axis(Axis::rotary(true, [0.0, 1.0, 0.0], 1, None)).unwrap();
        let d = m.get_direction([0.0, 0.7, 0.0]);
        let (a, _) = m.get_abc_by_direction_both(d).unwrap();
        assert!((a[1] - 0.7).abs() < 1e-12);
        assert_eq!(
            m.get_abc_by_direction_both([0.0, 1.0, 0.0]),
            Err(ScriptError::DirectionNotSupported)
        );
    }

    #[test]
    fn closest_preferred_and_weights() {
        let mut m = table_ac();
        let current = [0.5, 0.0, 6.0];
        let near = m.get_closest_abc([0.5, 0.0, 0.2], current).unwrap();
        assert!((near[2] - (0.2 + TAU)).abs() < 1e-9);
        m.rotary[0].as_mut().unwrap().preference = Preference::Negative;
        assert_eq!(m.get_preference_weight([0.5, 0.0, 0.0], 0), -1);
        assert_eq!(m.get_preference_weight([-0.5, 0.0, 0.0], 0), 1);
        let p = m.get_preferred_abc([0.5, 0.0, 0.3]).unwrap();
        assert!(p[0] <= 0.0);
        assert!(dot(m.get_direction(p), m.get_direction([0.5, 0.0, 0.3])) > 1.0 - 1e-9);
        let r = m.remap_to_abc([0.0, 0.0, 10.0], [0.0, 0.0, 0.0]);
        assert!((r[2] - (10.0 - 2.0 * TAU)).abs() < 1e-12);
    }

    #[test]
    fn preserve_rotary_at_zero_keeps_current_c() {
        let m = table_ac();
        let out = m.preserve_rotary_at_zero([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0]);
        assert_eq!(out, [0.0, 0.0, 1.0]);
        let out = m.preserve_rotary_at_zero([0.2, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        assert_eq!(out, [0.2, 0.0, 0.0]);
    }

    #[test]
    fn axis_delta_modes() {
        assert_eq!(get_axis_delta(1.0, 1.000001, 1), 0.0);
        assert_eq!(get_axis_delta(1.0, 3.0, 1), 2.0);
        assert_eq!(get_axis_delta(1.0, -3.0, 2), f64::INFINITY);
        assert_eq!(get_axis_delta(1.0, 3.0, 3), f64::INFINITY);
        assert_eq!(get_axis_delta(1.0, 0.5, 4), f64::INFINITY);
        assert_eq!(get_axis_delta(1.0, 0.5, 5), 0.0);
    }

    #[test]
    fn remap_to_closest_modes() {
        let free = Axis::rotary(true, [0.0, 0.0, 1.0], 2, None);
        assert!((remap_to_closest(10.0, 0.5, &free, 1) - (0.5 + 2.0 * TAU)).abs() < 1e-9);
        assert!(remap_to_closest(0.0, -0.5, &free, 2) >= 0.0);
        assert!(remap_to_closest(0.0, 0.5, &free, 3) <= 0.0);
        assert_eq!(remap_to_closest(0.0, 0.5, &free, 0), 0.5);
    }
}
