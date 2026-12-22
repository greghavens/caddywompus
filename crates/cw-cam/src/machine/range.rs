//! `Range`: an interval of axis values, with the "non-range" (uninitialised) state.

use super::ScriptError;

/// Actuator kind of a range or axis.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Actuator {
    /// Linear (XYZ unit mapping).
    Linear,
    /// Rotational (ABC unit mapping).
    #[default]
    Rotational,
}

/// Maps values between internal units and the units a script sees. Lengths scale by
/// `xyz_scale` (external = internal × scale); the angle mapping is the identity in this build.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnitConsumer {
    /// External length per internal length.
    pub xyz_scale: f64,
}

impl Default for UnitConsumer {
    fn default() -> Self {
        UnitConsumer { xyz_scale: 1.0 }
    }
}

impl UnitConsumer {
    /// Internal to external by actuator.
    #[must_use]
    pub fn to_external(&self, v: f64, actuator: Actuator) -> f64 {
        match actuator {
            Actuator::Linear => v * self.xyz_scale,
            Actuator::Rotational => v,
        }
    }

    /// External to internal by actuator.
    #[must_use]
    pub fn to_internal(&self, v: f64, actuator: Actuator) -> f64 {
        match actuator {
            Actuator::Linear => v / self.xyz_scale,
            Actuator::Rotational => v,
        }
    }
}

/// Absolute tolerance of [`Range::is_within`] (internal units).
pub const RANGE_TOLERANCE: f64 = 1e-6;

/// An interval `[min, max]`; `max < min` is a non-range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Range {
    /// Lower bound (internal units).
    pub min: f64,
    /// Upper bound (internal units).
    pub max: f64,
    /// Actuator (selects the unit mapping).
    pub actuator: Actuator,
    /// Unit mapping.
    pub units: UnitConsumer,
}

impl Default for Range {
    /// The non-range: min = 1, max = 0.
    fn default() -> Self {
        Range {
            min: 1.0,
            max: 0.0,
            actuator: Actuator::Rotational,
            units: UnitConsumer::default(),
        }
    }
}

impl Range {
    /// `Range(v)`: min = max = v.
    #[must_use]
    pub fn point(v: f64) -> Self {
        Range {
            min: v,
            max: v,
            ..Range::default()
        }
    }

    /// `Range(a, b, actuator)`: the bounds are ordered.
    #[must_use]
    pub fn new(a: f64, b: f64, actuator: Actuator) -> Self {
        Range {
            min: a.min(b),
            max: a.max(b),
            actuator,
            units: UnitConsumer::default(),
        }
    }

    /// True when `max < min`.
    #[must_use]
    pub fn is_non_range(&self) -> bool {
        self.max < self.min
    }

    fn check(&self) -> Result<(), ScriptError> {
        if self.is_non_range() {
            Err(ScriptError::RangeNotInitialized)
        } else {
            Ok(())
        }
    }

    /// Minimum in external units.
    ///
    /// # Errors
    /// On a non-range.
    pub fn minimum(&self) -> Result<f64, ScriptError> {
        self.check()?;
        Ok(self.units.to_external(self.min, self.actuator))
    }

    /// Maximum in external units.
    ///
    /// # Errors
    /// On a non-range.
    pub fn maximum(&self) -> Result<f64, ScriptError> {
        self.check()?;
        Ok(self.units.to_external(self.max, self.actuator))
    }

    /// Middle in external units.
    ///
    /// # Errors
    /// On a non-range.
    pub fn middle(&self) -> Result<f64, ScriptError> {
        self.check()?;
        Ok(self
            .units
            .to_external((self.min + self.max) / 2.0, self.actuator))
    }

    /// Span in external units.
    ///
    /// # Errors
    /// On a non-range.
    pub fn span(&self) -> Result<f64, ScriptError> {
        self.check()?;
        Ok(self.units.to_external(self.max - self.min, self.actuator))
    }

    /// `(v − min)/(max − min)`, no clamping and no unit mapping.
    ///
    /// # Errors
    /// On a non-range.
    pub fn get_u(&self, v: f64) -> Result<f64, ScriptError> {
        self.check()?;
        Ok((v - self.min) / (self.max - self.min))
    }

    /// v inside the bounds, otherwise the nearer bound.
    ///
    /// # Errors
    /// On a non-range.
    pub fn clamp(&self, v: f64) -> Result<f64, ScriptError> {
        self.check()?;
        Ok(if v < self.min {
            self.min
        } else if v > self.max {
            self.max
        } else {
            v
        })
    }

    /// `min ≤ v + 1e-6` and `v − 1e-6 ≤ max`.
    ///
    /// # Errors
    /// On a non-range.
    pub fn is_within(&self, v: f64) -> Result<bool, ScriptError> {
        self.check()?;
        Ok(self.within(v))
    }

    /// [`Range::is_within`] for a range known to be set.
    pub(crate) fn within(&self, v: f64) -> bool {
        self.min <= v + RANGE_TOLERANCE && v - RANGE_TOLERANCE <= self.max
    }

    /// Becomes `[v, v]` on a non-range, otherwise extends to include v.
    pub fn expand_to(&mut self, v: f64) {
        if self.is_non_range() {
            self.min = v;
            self.max = v;
        } else {
            self.min = self.min.min(v);
            self.max = self.max.max(v);
        }
    }

    /// On a non-range copies only r's bounds; otherwise the union. No check on r.
    pub fn expand_to_range(&mut self, r: &Range) {
        if self.is_non_range() {
            self.min = r.min;
            self.max = r.max;
        } else {
            self.min = self.min.min(r.min);
            self.max = self.max.max(r.max);
        }
    }

    /// Widens by d on both sides when d > 0.
    ///
    /// # Errors
    /// On a non-range.
    pub fn grow(&mut self, d: f64) -> Result<(), ScriptError> {
        self.check()?;
        if d > 0.0 {
            self.min -= d;
            self.max += d;
        }
        Ok(())
    }

    /// Narrows by d on both sides when d > 0; collapses to the midpoint of the adjusted bounds
    /// when they cross.
    ///
    /// # Errors
    /// On a non-range.
    pub fn reduce(&mut self, d: f64) -> Result<(), ScriptError> {
        self.check()?;
        if d > 0.0 {
            self.min += d;
            self.max -= d;
            if self.max < self.min {
                let m = (self.min + self.max) / 2.0;
                self.min = m;
                self.max = m;
            }
        }
        Ok(())
    }

    /// Adds d to both bounds (no unit mapping).
    ///
    /// # Errors
    /// On a non-range.
    pub fn translate(&mut self, d: f64) -> Result<(), ScriptError> {
        self.check()?;
        self.min += d;
        self.max += d;
        Ok(())
    }

    /// `[min; max]` from the internal values.
    ///
    /// # Errors
    /// On a non-range.
    pub fn to_string_checked(&self) -> Result<String, ScriptError> {
        self.check()?;
        Ok(format!("[{}; {}]", self.min, self.max))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn construction_and_non_range() {
        let r = Range::default();
        assert!(r.is_non_range());
        assert_eq!(r.minimum(), Err(ScriptError::RangeNotInitialized));
        let r = Range::new(5.0, -5.0, Actuator::Linear);
        assert_eq!((r.min, r.max), (-5.0, 5.0));
        assert_eq!(r.get_u(0.0).unwrap(), 0.5);
        assert_eq!(r.clamp(7.0).unwrap(), 5.0);
        assert!(r.is_within(5.000_000_9).unwrap());
        assert!(!r.is_within(5.000_002).unwrap());
        assert_eq!(r.to_string_checked().unwrap(), "[-5; 5]");
    }

    #[test]
    fn expand_grow_reduce() {
        let mut r = Range::default();
        r.expand_to(3.0);
        assert_eq!((r.min, r.max), (3.0, 3.0));
        r.expand_to(-1.0);
        assert_eq!((r.min, r.max), (-1.0, 3.0));
        r.grow(-1.0).unwrap();
        assert_eq!((r.min, r.max), (-1.0, 3.0));
        r.grow(1.0).unwrap();
        assert_eq!((r.min, r.max), (-2.0, 4.0));
        r.reduce(10.0).unwrap();
        assert_eq!((r.min, r.max), (1.0, 1.0));
        let mut n = Range {
            actuator: Actuator::Linear,
            ..Range::default()
        };
        n.expand_to_range(&Range::new(0.0, 2.0, Actuator::Rotational));
        assert_eq!((n.min, n.max, n.actuator), (0.0, 2.0, Actuator::Linear));
        assert!(Range::default().translate(1.0).is_err());
    }

    #[test]
    fn unit_mapping() {
        let mut r = Range::new(0.0, 10.0, Actuator::Linear);
        r.units.xyz_scale = 0.1;
        assert_eq!(r.maximum().unwrap(), 1.0);
        r.actuator = Actuator::Rotational;
        assert_eq!(r.maximum().unwrap(), 10.0);
    }
}
