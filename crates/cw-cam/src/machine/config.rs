//! `MachineConfiguration`: three linear and up to three rotary axes, with the orientation
//! algorithms a post uses (supported directions, inverse kinematics, preferences, remapping).
//!
//! Forward kinematics rotates the normalized spindle axis by U, then V, then W, each about its
//! effective axis (the normalized axis vector, reversed for a head axis) with right-handed
//! positive angles: d = R(W, w) R(V, v) R(U, u) s.

use std::f64::consts::{PI, TAU};

use super::ScriptError;
use super::axis::{Axis, Preference, wrap};
use super::range::{Actuator, Range};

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
/// Maximum number of W steps of the three-axis search.
pub const MAX_AGGREGATE_STEPS: f64 = 1002.0;
/// Angle within which the spindle counts as already aligned with the target (0.005°).
pub const IK_ALIGNED_ANGLE: f64 = 8.7266e-5;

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
            return Err(ScriptError::AxisInvalid(
                axis.status_description().to_string(),
            ));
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

    /// The machine's own interpolation mode from its enabled rotary axes: synchronized (1)
    /// when none is TCP-enabled, tool tip (2) when all are, mixed (3) otherwise.
    #[must_use]
    pub fn interpolation_mode(&self) -> u32 {
        use crate::enums::interpolation::{MIXED, SYNCHRONIZED, TOOL_TIP};
        let axes = self.enabled_rotary();
        let tcp = axes.iter().filter(|a| a.tcp).count();
        if tcp == 0 {
            SYNCHRONIZED
        } else if tcp == axes.len() {
            TOOL_TIP
        } else {
            MIXED
        }
    }

    /// Forward kinematics: the spindle axis rotated by U, then V, then W.
    #[must_use]
    pub fn get_direction(&self, abc: V3) -> V3 {
        let mut d = unit(self.spindle_axis);
        for a in self.enabled_rotary() {
            d = rotate(d, unit(a.effective_axis()), abc[a.coordinate as usize]);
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

    /// The enabled rotary axis in slot `i` (U = 0, V = 1, W = 2), which must be rotational.
    fn rotary_slot(&self, i: usize) -> Result<&Axis, ScriptError> {
        match &self.rotary[i] {
            Some(a) if a.is_enabled() && a.actuator == Actuator::Rotational => Ok(a),
            Some(a) if a.is_enabled() => Err(ScriptError::RotationalRequired),
            _ => Err(ScriptError::ConfigurationNotSupported),
        }
    }

    fn slot_enabled(&self, i: usize) -> bool {
        self.rotary[i].as_ref().is_some_and(Axis::is_enabled)
    }

    /// Both inverse-kinematics solutions for direction d.
    ///
    /// - No rotary axis: (0, 0, 0) twice.
    /// - One axis: θ = acos(s·t), wrapped into the axis range when it has one, then negated
    ///   when the negative rotation points closer to t; both solutions are equal.
    /// - Two axes (U, V; W disabled): the U angles are −φ ± acos x of the planar construction,
    ///   each wrapped into U's range (or [−π, π]); the smaller magnitude comes first (θ1 on a
    ///   tie). V turns the U-rotated spindle onto t about V. When s already points along t
    ///   (within 0.005°) the first solution is (0, 0); the second is computed only when the two
    ///   U angles differ by more than twice that angle.
    /// - Three axes: W is fixed when its range is a single value, the bound of smaller
    ///   magnitude when it has no resolution, and otherwise searched in resolution steps from
    ///   the index nearest zero outwards (preferred sign first); for each W the two-axis solve
    ///   runs on U and V rotated about W, and the pair with the strictly best match wins.
    ///
    /// Every result must then reproduce t (getDirection · t ≥ 0.9999999) for the first and
    /// the second solution; ranges are not checked again.
    ///
    /// # Errors
    /// Unsupported axis setup, too many W steps, or a direction the result does not reach.
    pub fn get_abc_by_direction_both(&self, d: V3) -> Result<(V3, V3), ScriptError> {
        let t = unit(d);
        let s = unit(self.spindle_axis);
        let k = IK_ALIGNED_ANGLE.cos();
        let enabled = self.enabled_rotary();
        let (first, second) = match enabled.len() {
            0 => ([0.0; 3], [0.0; 3]),
            1 => {
                let a = enabled[0];
                if a.actuator != Actuator::Rotational {
                    return Err(ScriptError::RotationalRequired);
                }
                let e = unit(a.effective_axis());
                let mut theta = dot(s, t).clamp(-1.0, 1.0).acos();
                if !a.range.is_non_range() {
                    theta = wrap(theta, TAU, &a.range);
                }
                if dot(rotate(s, e, theta), t) < dot(rotate(s, e, -theta), t) {
                    theta = -theta;
                }
                let mut abc = [0.0; 3];
                abc[a.coordinate as usize] = theta;
                (abc, abc)
            }
            2 => {
                let (u, v) = (self.rotary_slot(0)?, self.rotary_slot(1)?);
                if self.slot_enabled(2) {
                    return Err(ScriptError::ConfigurationNotSupported);
                }
                let (a, b) = (unit(u.effective_axis()), unit(v.effective_axis()));
                let (p, q) = match two_axis_u(s, t, a, b) {
                    None if dot(s, t) < k => return Err(ScriptError::DirectionNotSupported),
                    None => ([0.0; 2], [0.0; 2]),
                    Some((t1, t2)) => {
                        let full = Range::new(-PI, PI, Actuator::Rotational);
                        let ur = if u.range.is_non_range() {
                            &full
                        } else {
                            &u.range
                        };
                        let vr = if v.range.is_non_range() {
                            &full
                        } else {
                            &v.range
                        };
                        let (t1, t2) = (wrap(t1, TAU, ur), wrap(t2, TAU, ur));
                        let (tf, ts) = if t2.abs() < t1.abs() {
                            (t2, t1)
                        } else {
                            (t1, t2)
                        };
                        let first = if dot(s, t) >= k {
                            [0.0, 0.0]
                        } else {
                            [tf, wrap(v_angle(s, t, a, b, tf), TAU, vr)]
                        };
                        let second = if (tf - ts).abs() >= 2.0 * k.acos() {
                            [ts, wrap(v_angle(s, t, a, b, ts), TAU, vr)]
                        } else {
                            first
                        };
                        (first, second)
                    }
                };
                let pack = |x: [f64; 2]| {
                    let mut abc = [0.0; 3];
                    abc[u.coordinate as usize] = x[0];
                    abc[v.coordinate as usize] = x[1];
                    abc
                };
                (pack(p), pack(q))
            }
            _ => self.three_axis(s, t, k)?,
        };
        for sol in [first, second] {
            if dot(self.get_direction(sol), t) < DIRECTION_TOLERANCE {
                return Err(ScriptError::DirectionNotSupported);
            }
        }
        Ok((first, second))
    }

    /// The W candidates of the three-axis search, in search order.
    fn w_candidates(w: &Axis) -> Result<Vec<f64>, ScriptError> {
        let (min, max) = (w.range.min, w.range.max);
        if min == max {
            return Ok(vec![min]);
        }
        if w.resolution <= 0.0 {
            return Ok(vec![if max.abs() < min.abs() { max } else { min }]);
        }
        let res = w.resolution;
        let steps = (max - min) / res;
        if steps.is_nan() || steps > MAX_AGGREGATE_STEPS {
            return Err(ScriptError::TooManyAggregateSteps);
        }
        let n_min = (min / res).ceil() as i64;
        let n_max = (max / res).floor() as i64;
        let start = if min <= 0.0 && 0.0 <= max {
            0
        } else if min > 0.0 {
            n_min
        } else {
            n_max
        };
        let mut order = Vec::new();
        let mut dist = 0i64;
        while start + dist <= n_max || start - dist >= n_min {
            for i in if dist == 0 {
                vec![start]
            } else {
                vec![start + dist, start - dist]
            } {
                if (n_min..=n_max).contains(&i) {
                    order.push(i);
                }
            }
            dist += 1;
        }
        let preferred = |i: i64| match w.preference {
            Preference::Positive => i >= 0,
            Preference::Negative => i <= 0,
            Preference::None => true,
        };
        let (mut first, rest): (Vec<i64>, Vec<i64>) =
            order.into_iter().partition(|&i| preferred(i));
        first.extend(rest);
        Ok(first.into_iter().map(|i| i as f64 * res).collect())
    }

    fn three_axis(&self, s: V3, t: V3, k: f64) -> Result<(V3, V3), ScriptError> {
        let (u, v, w) = (
            self.rotary_slot(0)?,
            self.rotary_slot(1)?,
            self.rotary_slot(2)?,
        );
        let ew = unit(w.effective_axis());
        let pack = |x: [f64; 3]| {
            let mut abc = [0.0; 3];
            abc[u.coordinate as usize] = x[0];
            abc[v.coordinate as usize] = x[1];
            abc[w.coordinate as usize] = x[2];
            abc
        };
        let mut best = f64::NEG_INFINITY;
        let mut result = ([0.0; 3], [0.0; 3]);
        for wv in Self::w_candidates(w)? {
            let a = rotate(unit(u.effective_axis()), ew, wv);
            let b = rotate(unit(v.effective_axis()), ew, wv);
            let pair = if dot(s, t) >= k {
                let z = pack([0.0, 0.0, wv]);
                (z, z)
            } else {
                let Some((t1, mut t2)) = two_axis_u(s, t, a, b) else {
                    continue;
                };
                if t2 < -PI {
                    t2 += TAU;
                }
                let (tf, ts) = if t2.abs() < t1.abs() {
                    (t2, t1)
                } else {
                    (t1, t2)
                };
                let vfor = |th: f64| {
                    if dot(rotate(s, a, th), t) >= k {
                        0.0
                    } else {
                        v_angle(s, t, a, b, th)
                    }
                };
                (pack([tf, vfor(tf), wv]), pack([ts, vfor(ts), wv]))
            };
            let score = |x: V3| dot(self.get_direction(x), t).clamp(-1.0, 1.0);
            let sc = score(pair.0).max(score(pair.1));
            if sc > best {
                best = sc;
                result = pair;
            }
        }
        Ok(result)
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
        Ok(if dist(b, current) < dist(a, current) {
            b
        } else {
            a
        })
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

/// The two U angles that bring the V component of the rotated spindle to t's (`None` when
/// the construction degenerates).
fn two_axis_u(s: V3, t: V3, a: V3, b: V3) -> Option<(f64, f64)> {
    let k = dot(b, a) * dot(a, s);
    let p = dot(b, s) - k;
    let q = dot(cross(a, b), s);
    let r = (p * p + q * q).sqrt();
    if r <= 0.0 {
        return None;
    }
    let phi = q.atan2(p);
    let x = ((dot(b, t) - k) / r).clamp(-1.0, 1.0).acos();
    Some((-phi + x, -phi - x))
}

/// The V angle that turns the spindle, rotated by `theta` about `a`, onto t about `b`.
fn v_angle(s: V3, t: V3, a: V3, b: V3, theta: f64) -> f64 {
    let v0 = rotate(s, a, theta);
    let vp = sub(v0, scale(b, dot(v0, b)));
    let tp = sub(t, scale(b, dot(t, b)));
    -dot(vp, cross(b, tp)).atan2(dot(vp, tp))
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
        m.add_axis(Axis::rotary(true, [0.0, 0.0, 1.0], 2, None))
            .unwrap();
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
            m.add_axis(Axis::rotary(true, [0.0, 0.0, 1.0], c, None))
                .unwrap();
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
    fn interpolation_mode_from_axes() {
        use crate::enums::{MachineNonTCPInterpolationMode as N, MachineTCPInterpolationMode as T};
        let mut m = table_ac();
        assert_eq!(m.interpolation_mode(), 2);
        m.rotary.iter_mut().flatten().next().unwrap().tcp = false;
        assert_eq!(m.interpolation_mode(), 3);
        m.rotary.iter_mut().flatten().for_each(|a| a.tcp = false);
        assert_eq!(m.interpolation_mode(), 1);
        assert_eq!(MachineConfiguration::empty().interpolation_mode(), 1);
        assert_eq!(
            T::MachineTCPInterpolationMode_SynchronizedAxes.to_internal(),
            1
        );
        assert_eq!(
            T::MachineTCPInterpolationMode_IndependentAxes.to_internal(),
            0
        );
        assert_eq!(
            T::from_internal(2),
            Some(T::MachineTCPInterpolationMode_ToolTip)
        );
        assert_eq!(T::from_internal(3), None);
        assert_eq!(
            N::MachineNonTCPInterpolationMode_IndependentAxes.to_internal(),
            0
        );
        assert_eq!(
            N::from_internal(1),
            Some(N::MachineNonTCPInterpolationMode_SynchronizedAxes)
        );
    }

    #[test]
    fn no_rotary_axis_only_reaches_the_spindle() {
        let m = MachineConfiguration::default();
        assert_eq!(
            m.get_abc_by_direction_both([0.0, 0.0, 1.0]),
            Ok(([0.0; 3], [0.0; 3]))
        );
        assert_eq!(
            m.get_abc_by_direction_both([1.0, 0.0, 0.0]),
            Err(ScriptError::DirectionNotSupported)
        );
    }

    #[test]
    fn two_axis_aligned_and_second_solution() {
        let m = table_ac();
        // Already aligned: both solutions are zero.
        assert_eq!(
            m.get_abc_by_direction_both([0.0, 0.0, 1.0]),
            Ok(([0.0; 3], [0.0; 3]))
        );
        // A W axis enabled next to U and V is a three-axis machine; disabling V is refused.
        let mut bad = MachineConfiguration::default();
        bad.rotary[1] = Some(Axis::rotary(true, [0.0, 0.0, 1.0], 2, None));
        bad.rotary[2] = Some(Axis::rotary(true, [1.0, 0.0, 0.0], 0, None));
        assert_eq!(
            bad.get_abc_by_direction_both([0.0, 1.0, 0.0]),
            Err(ScriptError::ConfigurationNotSupported)
        );
    }

    #[test]
    fn w_search_order() {
        let mut w = Axis::rotary(
            true,
            [0.0, 0.0, 1.0],
            2,
            Some(Range::new(-0.35, 0.2, Actuator::Rotational)),
        );
        w.resolution = 0.1;
        let c = MachineConfiguration::w_candidates(&w).unwrap();
        let idx: Vec<i64> = c.iter().map(|x| (x / 0.1).round() as i64).collect();
        assert_eq!(idx, vec![0, 1, -1, 2, -2, -3]);
        w.preference = Preference::Negative;
        let c = MachineConfiguration::w_candidates(&w).unwrap();
        let idx: Vec<i64> = c.iter().map(|x| (x / 0.1).round() as i64).collect();
        assert_eq!(idx, vec![0, -1, -2, -3, 1, 2]);
        w.range = Range::new(0.25, 0.55, Actuator::Rotational);
        w.preference = Preference::None;
        let idx: Vec<i64> = MachineConfiguration::w_candidates(&w)
            .unwrap()
            .iter()
            .map(|x| (x / 0.1).round() as i64)
            .collect();
        assert_eq!(idx, vec![3, 4, 5]);
        w.range = Range::new(0.4, 0.4, Actuator::Rotational);
        assert_eq!(MachineConfiguration::w_candidates(&w).unwrap(), vec![0.4]);
        w.range = Range::new(-0.5, 0.3, Actuator::Rotational);
        w.resolution = 0.0;
        assert_eq!(MachineConfiguration::w_candidates(&w).unwrap(), vec![0.3]);
        w.resolution = 1e-4;
        assert_eq!(
            MachineConfiguration::w_candidates(&w),
            Err(ScriptError::TooManyAggregateSteps)
        );
    }

    #[test]
    fn three_axis_search_reaches_the_direction() {
        let mut m = table_ac();
        let mut w = Axis::rotary(
            true,
            [0.0, 1.0, 0.0],
            1,
            Some(Range::new(-0.5, 0.5, Actuator::Rotational)),
        );
        w.resolution = 0.05;
        m.add_axis(w).unwrap();
        let d = m.get_direction([0.4, 0.2, 0.9]);
        let (a, b) = m.get_abc_by_direction_both(d).unwrap();
        assert!(dot(m.get_direction(a), d) >= DIRECTION_TOLERANCE);
        assert!(dot(m.get_direction(b), d) >= DIRECTION_TOLERANCE);
    }

    #[test]
    fn single_axis_ik() {
        let mut m = MachineConfiguration::default();
        m.add_axis(Axis::rotary(true, [0.0, 1.0, 0.0], 1, None))
            .unwrap();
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
