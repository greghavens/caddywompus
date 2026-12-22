//! Kinematic solver: Cartesian tool positions and directions to machine axis values, with the
//! overtravel check of the result.
//!
//! Two solvers as in the original: three independent linear axes plus rotary axes (rotary
//! values from the tool direction, then the linear values from the position), and two linear
//! axes (lathes: X radius and Z, with the rotary C from the polar angle). Rotations act on the
//! part about each rotary axis line (offset point and effective direction); the exact pivot
//! treatment of head axes is open (UNCERTAIN.md item 21).

use super::ScriptError;
use super::axis::Axis;
use super::config::{MachineConfiguration, rotate};
use super::overtravel::{AxisLimit, Violation, compute_value_violation};
use super::range::Range;

/// Solver flavour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolverKind {
    /// Three linear axes plus rotary axes.
    ThreeLinearPlusIk,
    /// Two linear axes (lathe) plus rotary axes.
    TwoLinearPlus,
}

/// Why a solve failed.
#[derive(Clone, Debug, PartialEq)]
pub enum SolveError {
    /// The configuration has neither two nor three linear axes.
    UnsupportedMachine,
    /// The orientation cannot be reached.
    Orientation(ScriptError),
}

impl std::fmt::Display for SolveError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SolveError::UnsupportedMachine => {
                f.write_str("the solver failed, probably because the machine's linear axes are not independent")
            }
            SolveError::Orientation(e) => write!(f, "the solver failed: {e}"),
        }
    }
}

/// A solved machine pose.
#[derive(Clone, Debug, PartialEq)]
pub struct Pose {
    /// Axis values in [`MachineSolver::axis_ordering`] order (linear, then rotary in radians).
    pub values: Vec<f64>,
    /// Limit violations of the values.
    pub violations: Vec<Violation>,
}

/// The machine solver.
#[derive(Clone, Debug)]
pub struct MachineSolver {
    config: MachineConfiguration,
    kind: SolverKind,
    linear: Vec<Axis>,
    rotary: Vec<Axis>,
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

impl MachineSolver {
    /// Builds the solver for a configuration.
    ///
    /// # Errors
    /// A configuration with fewer than two linear axes.
    pub fn new(config: &MachineConfiguration) -> Result<Self, SolveError> {
        let linear: Vec<Axis> = config.linear.iter().flatten().cloned().collect();
        let rotary: Vec<Axis> = config
            .rotary
            .iter()
            .flatten()
            .filter(|a| a.is_enabled())
            .cloned()
            .collect();
        let kind = match linear.len() {
            3 => SolverKind::ThreeLinearPlusIk,
            2 => SolverKind::TwoLinearPlus,
            _ => return Err(SolveError::UnsupportedMachine),
        };
        Ok(MachineSolver {
            config: config.clone(),
            kind,
            linear,
            rotary,
        })
    }

    /// The solver flavour.
    #[must_use]
    pub fn kind(&self) -> SolverKind {
        self.kind
    }

    /// (name, part id) of each axis in value order.
    #[must_use]
    pub fn axis_ordering(&self) -> Vec<(String, String)> {
        self.linear
            .iter()
            .chain(&self.rotary)
            .enumerate()
            .map(|(i, a)| {
                let fallback = ["X", "Y", "Z"]
                    .get(a.coordinate.max(0) as usize)
                    .copied()
                    .unwrap_or("?");
                let name = if a.name.is_empty() {
                    if i < self.linear.len() {
                        fallback.to_string()
                    } else {
                        ["A", "B", "C"]
                            .get(a.coordinate.max(0) as usize)
                            .copied()
                            .unwrap_or("?")
                            .to_string()
                    }
                } else {
                    a.name.clone()
                };
                (name, a.part_id.clone())
            })
            .collect()
    }

    /// Limits of each axis in value order.
    #[must_use]
    pub fn limits(&self) -> Vec<AxisLimit> {
        self.axis_ordering()
            .into_iter()
            .zip(self.linear.iter().chain(&self.rotary))
            .map(|((name, part_id), a)| AxisLimit {
                name,
                part_id,
                range: if a.is_cyclic() { Range::default() } else { a.range },
            })
            .collect()
    }

    /// Solves a tool tip position and tool direction (part coordinates).
    ///
    /// # Errors
    /// Unreachable orientation.
    pub fn solve(&self, position: [f64; 3], direction: [f64; 3]) -> Result<Pose, SolveError> {
        let abc = if self.rotary.is_empty() {
            [0.0; 3]
        } else if dot_unit(direction, self.config.spindle_axis) >= super::config::DIRECTION_TOLERANCE
        {
            [0.0; 3]
        } else {
            self.config
                .get_abc_by_direction(direction)
                .map_err(SolveError::Orientation)?
        };
        let mut values = Vec::with_capacity(self.linear.len() + self.rotary.len());
        match self.kind {
            SolverKind::ThreeLinearPlusIk => {
                let mut p = position;
                for a in self.rotary.iter().rev() {
                    let ang = abc[a.coordinate as usize];
                    p = add(rotate(sub(p, a.offset), a.effective_axis(), -ang), a.offset);
                }
                for a in &self.linear {
                    values.push(p[a.coordinate.clamp(0, 2) as usize]);
                }
                for a in &self.rotary {
                    values.push(abc[a.coordinate as usize]);
                }
            }
            SolverKind::TwoLinearPlus => {
                let radius = position[0].hypot(position[1]);
                let polar = position[1].atan2(position[0]);
                for a in &self.linear {
                    values.push(if a.coordinate == 0 { radius } else { position[2] });
                }
                for a in &self.rotary {
                    values.push(if a.coordinate == 2 { polar } else { abc[a.coordinate as usize] });
                }
            }
        }
        let violations = self
            .limits()
            .iter()
            .zip(&values)
            .filter_map(|(l, v)| compute_value_violation(l, *v))
            .collect();
        Ok(Pose { values, violations })
    }
}

fn dot_unit(a: [f64; 3], b: [f64; 3]) -> f64 {
    let la = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    let lb = (b[0] * b[0] + b[1] * b[1] + b[2] * b[2]).sqrt();
    if la == 0.0 || lb == 0.0 {
        return 0.0;
    }
    (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (la * lb)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::range::Actuator;

    fn three_axis() -> MachineConfiguration {
        let mut m = MachineConfiguration::empty();
        for c in 0..3 {
            let mut v = [0.0; 3];
            v[c as usize] = 1.0;
            m.add_axis(Axis::linear(c, v, Some(Range::new(-100.0, 100.0, Actuator::Linear))))
                .unwrap();
        }
        m
    }

    #[test]
    fn three_axis_passthrough_and_overtravel() {
        let s = MachineSolver::new(&three_axis()).unwrap();
        assert_eq!(s.kind(), SolverKind::ThreeLinearPlusIk);
        let p = s.solve([1.0, 2.0, 3.0], [0.0, 0.0, 1.0]).unwrap();
        assert_eq!(p.values, vec![1.0, 2.0, 3.0]);
        assert!(p.violations.is_empty());
        let p = s.solve([150.0, 0.0, 0.0], [0.0, 0.0, 1.0]).unwrap();
        assert_eq!(p.violations.len(), 1);
        assert_eq!(p.violations[0].axis, "X");
        assert_eq!(s.axis_ordering()[2].0, "Z");
    }

    #[test]
    fn five_axis_table_rotation() {
        let mut m = three_axis();
        m.add_axis(Axis::rotary(true, [1.0, 0.0, 0.0], 0, Some(Range::new(-2.0, 2.0, Actuator::Rotational))))
            .unwrap();
        m.add_axis(Axis::rotary(true, [0.0, 0.0, 1.0], 2, None)).unwrap();
        let s = MachineSolver::new(&m).unwrap();
        let abc = [0.4, 0.0, 0.9];
        let d = m.get_direction(abc);
        let pose = s.solve([10.0, 5.0, 2.0], d).unwrap();
        assert_eq!(pose.values.len(), 5);
        // The machine tool axis after undoing the table rotations is the spindle axis.
        let mut back = d;
        for (a, v) in s.rotary.iter().rev().zip(pose.values[3..].iter().rev()) {
            back = rotate(back, a.effective_axis(), -v);
        }
        assert!((back[2] - 1.0).abs() < 1e-9);
        // Out of the A range: solved, and reported as an overtravel of A.
        let far = s.solve([0.0; 3], m.get_direction([3.0, 0.0, 0.0])).unwrap();
        assert_eq!(far.violations.len(), 1);
        assert!(s.solve([0.0; 3], [0.0, 1.0, 0.0]).is_ok());
    }

    #[test]
    fn lathe_solver() {
        let mut m = MachineConfiguration::empty();
        m.add_axis(Axis::linear(0, [1.0, 0.0, 0.0], None)).unwrap();
        m.add_axis(Axis::linear(2, [0.0, 0.0, 1.0], None)).unwrap();
        m.add_axis(Axis::rotary(true, [0.0, 0.0, 1.0], 2, None)).unwrap();
        let s = MachineSolver::new(&m).unwrap();
        assert_eq!(s.kind(), SolverKind::TwoLinearPlus);
        let p = s.solve([0.0, 3.0, -4.0], [0.0, 0.0, 1.0]).unwrap();
        assert_eq!(p.values[0], 3.0);
        assert_eq!(p.values[1], -4.0);
        assert!((p.values[2] - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert_eq!(
            MachineSolver::new(&MachineConfiguration::empty()).unwrap_err(),
            SolveError::UnsupportedMachine
        );
    }
}
