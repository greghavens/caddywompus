//! Transient thermal studies.
//!
//! A transient thermal study is created from the Simulation workspace, not
//! through the API: the API's study-type enumeration has no value for it, so
//! [`crate::study::Study::study_type`] reports `UnknownStudyType` and the
//! API's `solve()` refuses it. It is solved locally through the workspace's
//! local-solve command ([`crate::document::Studies::solve_locally`]), the
//! same local path the steady thermal study takes.
//!
//! The study's setup is the thermal setup: the same loads, contacts and
//! validation rules as a steady thermal study. What it adds is its general
//! settings ([`ThermalTransientGeneralSettings`]):
//!
//! | Setting | Default | Limits (inclusive) |
//! |---|---|---|
//! | initial temperature | 20 °C (293.15 K) | 0 to 1e35 K |
//! | end time | 10 s | 1e-4 to 1e35 s |
//! | output interval | 1 s | 1e-4 to 1e35 s |
//! | output count | 2 | 1 to 1,000,000 |
//! | output interval type | actual time | actual time, total number |
//! | heat conductance | blank | 0 to 1e35 |
//!
//! A setter always stores its value and reports the setting's health:
//! healthy when the value passes the setting's range (the rules of
//! [`crate::ranges::DblRange`]), out of range otherwise. A study with an
//! out-of-range setting is not ready to solve.
//!
//! # Solution
//!
//! The temperatures start uniform at the initial temperature and are
//! integrated in time by [`crate::heat::solve_thermal_transient`] (implicit
//! Euler on the lumped heat capacity). Results are reported at the output
//! times of [`ThermalTransientGeneralSettings::output_times`]:
//!
//! * by actual time, every whole multiple of the output interval below the
//!   end time, then the end time itself;
//! * by total number, the end time divided into that many equal parts.

use crate::ranges::{DblRange, IntRange};

/// The default-name format of a transient thermal study; `%1%` is the
/// running study number.
pub const DEFAULT_NAME_FORMAT: &str = "Study %1% - Transient Thermal";

/// The case name of a transient thermal study.
pub const CASE_NAME: &str = "Transient Thermal";

/// The study-type tag of a transient thermal study in the job setup.
pub const CASE_TAG: &str = "SimCaseThermalTransient";

/// The default initial temperature, K (20 °C).
pub const DEFAULT_INITIAL_TEMPERATURE: f64 = 293.15;
/// The default end time, s.
pub const DEFAULT_END_TIME: f64 = 10.0;
/// The default output interval, s.
pub const DEFAULT_OUTPUT_INTERVAL: f64 = 1.0;
/// The default number of outputs.
pub const DEFAULT_OUTPUT_COUNT: i32 = 2;

/// The initial temperature's limits, K.
pub const INITIAL_TEMPERATURE_LIMITS: DblRange = DblRange::limits(0.0, 1e35);
/// The end time's limits, s.
pub const END_TIME_LIMITS: DblRange = DblRange::limits(1e-4, 1e35);
/// The output interval's limits, s.
pub const OUTPUT_INTERVAL_LIMITS: DblRange = DblRange::limits(1e-4, 1e35);
/// The output count's limits.
pub const OUTPUT_COUNT_LIMITS: IntRange = IntRange::limits(1, 1_000_000);
/// The heat conductance's limits.
pub const HEAT_CONDUCTANCE_LIMITS: DblRange = DblRange::limits(0.0, 1e35);

/// How the output times are given.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OutputIntervalType {
    /// Every output interval (seconds of problem time).
    #[default]
    ActualTime = 0,
    /// A total number of equally spaced outputs.
    TotalNumber = 1,
}

impl OutputIntervalType {
    /// The type for its stored value; any value other than 0 is the total
    /// number.
    #[must_use]
    pub const fn from_raw(raw: i32) -> Self {
        if raw == 0 {
            Self::ActualTime
        } else {
            Self::TotalNumber
        }
    }

    /// The stored value.
    #[must_use]
    pub const fn raw(self) -> i32 {
        self as i32
    }

    /// The display text.
    #[must_use]
    pub const fn text(self) -> &'static str {
        match self {
            Self::ActualTime => "Actual Time",
            Self::TotalNumber => "Total Number",
        }
    }
}

/// The health a setting reports after a set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingHealth {
    /// The value is within the setting's limits.
    Healthy,
    /// The value is outside the setting's limits.
    OutOfRange,
}

impl SettingHealth {
    const fn of(ok: bool) -> Self {
        if ok { Self::Healthy } else { Self::OutOfRange }
    }
}

/// The general settings of a transient thermal study. Values are in the
/// internal units (K, s).
#[derive(Debug, Clone, PartialEq)]
pub struct ThermalTransientGeneralSettings {
    pub(crate) initial_temperature: f64,
    pub(crate) end_time: f64,
    pub(crate) output_interval: f64,
    pub(crate) output_count: i32,
    pub(crate) output_interval_type: OutputIntervalType,
    pub(crate) heat_conductance: Option<f64>,
}

impl Default for ThermalTransientGeneralSettings {
    fn default() -> Self {
        Self {
            initial_temperature: DEFAULT_INITIAL_TEMPERATURE,
            end_time: DEFAULT_END_TIME,
            output_interval: DEFAULT_OUTPUT_INTERVAL,
            output_count: DEFAULT_OUTPUT_COUNT,
            output_interval_type: OutputIntervalType::ActualTime,
            heat_conductance: None,
        }
    }
}

impl ThermalTransientGeneralSettings {
    /// The initial temperature, K.
    #[must_use]
    pub const fn initial_temperature(&self) -> f64 {
        self.initial_temperature
    }

    /// Sets the initial temperature, K.
    pub fn set_initial_temperature(&mut self, value: f64) -> SettingHealth {
        self.initial_temperature = value;
        SettingHealth::of(INITIAL_TEMPERATURE_LIMITS.is_in_range(value))
    }

    /// The end time, s.
    #[must_use]
    pub const fn end_time(&self) -> f64 {
        self.end_time
    }

    /// Sets the end time, s.
    pub fn set_end_time(&mut self, value: f64) -> SettingHealth {
        self.end_time = value;
        SettingHealth::of(END_TIME_LIMITS.is_in_range(value))
    }

    /// The output interval, s.
    #[must_use]
    pub const fn output_interval(&self) -> f64 {
        self.output_interval
    }

    /// Sets the output interval, s.
    pub fn set_output_interval(&mut self, value: f64) -> SettingHealth {
        self.output_interval = value;
        SettingHealth::of(OUTPUT_INTERVAL_LIMITS.is_in_range(value))
    }

    /// The number of outputs (used by [`OutputIntervalType::TotalNumber`]).
    #[must_use]
    pub const fn output_count(&self) -> i32 {
        self.output_count
    }

    /// Sets the number of outputs.
    pub fn set_output_count(&mut self, value: i32) -> SettingHealth {
        self.output_count = value;
        SettingHealth::of(OUTPUT_COUNT_LIMITS.is_in_range(i64::from(value)))
    }

    /// How the output times are given.
    #[must_use]
    pub const fn output_interval_type(&self) -> OutputIntervalType {
        self.output_interval_type
    }

    /// Sets how the output times are given.
    pub fn set_output_interval_type(&mut self, value: OutputIntervalType) {
        self.output_interval_type = value;
    }

    /// The heat conductance across thermal contacts that give none of their
    /// own (per unit area); `None` when blank, which joins the two sides
    /// perfectly.
    #[must_use]
    pub const fn heat_conductance(&self) -> Option<f64> {
        self.heat_conductance
    }

    /// Sets or blanks the heat conductance. A blank value is healthy.
    pub fn set_heat_conductance(&mut self, value: Option<f64>) -> SettingHealth {
        self.heat_conductance = value;
        SettingHealth::of(value.is_none_or(|v| HEAT_CONDUCTANCE_LIMITS.is_in_range(v)))
    }

    /// The names of the settings whose values are out of range, in the
    /// order the settings are listed.
    #[must_use]
    pub fn out_of_range(&self) -> Vec<&'static str> {
        let mut out = Vec::new();
        if !INITIAL_TEMPERATURE_LIMITS.is_in_range(self.initial_temperature) {
            out.push("Initial Temperature");
        }
        if !END_TIME_LIMITS.is_in_range(self.end_time) {
            out.push("End Time");
        }
        match self.output_interval_type {
            OutputIntervalType::ActualTime => {
                if !self.interval_fits() {
                    out.push("Output Interval");
                }
            }
            OutputIntervalType::TotalNumber => {
                if !OUTPUT_COUNT_LIMITS.is_in_range(i64::from(self.output_count)) {
                    out.push("Output Interval Total Number");
                }
            }
        }
        if let Some(v) = self.heat_conductance
            && !HEAT_CONDUCTANCE_LIMITS.is_in_range(v)
        {
            out.push("Heat Conductance");
        }
        out
    }

    // Apply the output count limit before allocating frames. Check the
    // millionth sample against the same end-time tolerance as output_times.
    fn interval_fits(&self) -> bool {
        OUTPUT_INTERVAL_LIMITS.is_in_range(self.output_interval)
            && (!END_TIME_LIMITS.is_in_range(self.end_time)
                || self.output_interval * 1_000_000. >= self.end_time - 1e-9 * self.end_time)
    }

    /// The times results are reported at, ascending and ending at the end
    /// time. Empty when the settings in use are out of range.
    #[must_use]
    pub fn output_times(&self) -> Vec<f64> {
        let end = self.end_time;
        if !END_TIME_LIMITS.is_in_range(end) {
            return Vec::new();
        }
        match self.output_interval_type {
            OutputIntervalType::ActualTime => {
                let step = self.output_interval;
                if !self.interval_fits() {
                    return Vec::new();
                }
                // Multiples of the interval closer to the end than this are
                // the end time itself.
                let tie = 1e-9 * end;
                let mut times = Vec::new();
                let mut k = 1.0_f64;
                loop {
                    let t = k * step;
                    if t >= end - tie {
                        break;
                    }
                    times.push(t);
                    k += 1.0;
                }
                times.push(end);
                times
            }
            OutputIntervalType::TotalNumber => {
                let n = self.output_count;
                if !OUTPUT_COUNT_LIMITS.is_in_range(i64::from(n)) {
                    return Vec::new();
                }
                (1..=n)
                    .map(|k| {
                        if k == n {
                            end
                        } else {
                            end * f64::from(k) / f64::from(n)
                        }
                    })
                    .collect()
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_and_limits() {
        let mut s = ThermalTransientGeneralSettings::default();
        assert_eq!(s.initial_temperature(), 293.15);
        assert_eq!(s.end_time(), 10.0);
        assert_eq!(s.output_interval(), 1.0);
        assert_eq!(s.output_count(), 2);
        assert_eq!(s.output_interval_type(), OutputIntervalType::ActualTime);
        assert_eq!(s.heat_conductance(), None);
        assert!(s.out_of_range().is_empty());

        // A rejected value is still stored, and reported.
        assert_eq!(s.set_end_time(5e-5), SettingHealth::OutOfRange);
        assert_eq!(s.end_time(), 5e-5);
        assert_eq!(s.out_of_range(), vec!["End Time"]);
        assert_eq!(s.set_end_time(1e-4), SettingHealth::Healthy);
        assert_eq!(s.set_initial_temperature(-1.0), SettingHealth::OutOfRange);
        assert_eq!(s.set_initial_temperature(0.0), SettingHealth::Healthy);
        assert_eq!(s.set_output_count(0), SettingHealth::OutOfRange);
        assert_eq!(s.set_output_count(1_000_000), SettingHealth::Healthy);
        assert_eq!(s.set_output_count(1_000_001), SettingHealth::OutOfRange);
        // The count only matters when outputs are given by number.
        assert!(s.out_of_range().is_empty());
        s.set_output_interval_type(OutputIntervalType::TotalNumber);
        assert_eq!(s.out_of_range(), vec!["Output Interval Total Number"]);
        assert_eq!(
            s.set_heat_conductance(Some(-2.0)),
            SettingHealth::OutOfRange
        );
        assert_eq!(s.set_heat_conductance(None), SettingHealth::Healthy);
        // A bound of 1e10 or more is not checked.
        assert_eq!(s.set_end_time(1e40), SettingHealth::Healthy);

        assert_eq!(OutputIntervalType::from_raw(0).text(), "Actual Time");
        assert_eq!(OutputIntervalType::from_raw(3).text(), "Total Number");
    }

    #[test]
    fn output_times() {
        let mut s = ThermalTransientGeneralSettings::default();
        assert_eq!(
            s.output_times(),
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0]
        );
        s.set_end_time(1e30);
        assert!(s.output_times().is_empty());
        assert_eq!(s.out_of_range(), ["Output Interval"]);
        s.set_end_time(10.);
        s.set_output_interval(3.0);
        assert_eq!(s.output_times(), vec![3.0, 6.0, 9.0, 10.0]);
        s.set_output_interval(20.0);
        assert_eq!(s.output_times(), vec![10.0]);
        s.set_output_interval_type(OutputIntervalType::TotalNumber);
        assert_eq!(s.output_times(), vec![5.0, 10.0]);
        s.set_output_count(4);
        assert_eq!(s.output_times(), vec![2.5, 5.0, 7.5, 10.0]);
        s.set_output_count(0);
        assert!(s.output_times().is_empty());
    }
}
