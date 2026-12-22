//! Kinematic solver of the machine simulation: Cartesian tool positions to machine axis values,
//! with the overtravel check of the result.
//!
//! The solver does no orientation inverse kinematics: rotary values come from the post's axis
//! values, or else stay at the current pose. The linear values are solved numerically. The
//! forward model moves the tool tip (the origin of the tool reference frame) by the head
//! rotaries, translates it by each linear axis (value × direction) and expresses it in table
//! coordinates through the table rotaries; every rotary turns about the line through its
//! offset point along its effective direction. With the rotaries fixed, the tip is recorded at
//! zero linear values and with each linear axis moved by +1; the differences form the
//! Jacobian J and the linear values are J⁻¹ (target − tip at zero). A lathe (two linear axes)
//! uses the normalized cross product of the two columns as the third and keeps only the first
//! two results; X is a plain displacement (radius-like) and C is not computed. The solve fails
//! only on a non-finite result; there is no residual check.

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
    /// The linear solve produced a value that is not finite.
    NotFinite,
}

impl std::fmt::Display for SolveError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SolveError::UnsupportedMachine => f.write_str(
                "the solver failed, probably because the machine's linear axes are not independent",
            ),
            SolveError::Orientation(e) => write!(f, "the solver failed: {e}"),
            SolveError::NotFinite => {
                f.write_str("the solver failed: the linear axes cannot reach the position")
            }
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
    kind: SolverKind,
    tool_tip: [f64; 3],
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
            kind,
            tool_tip: [0.0; 3],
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
                range: if a.is_cyclic() {
                    Range::default()
                } else {
                    a.range
                },
            })
            .collect()
    }

    /// Sets the tool tip (origin of the tool reference frame, in the head attach frame).
    pub fn set_tool_tip(&mut self, tip: [f64; 3]) {
        self.tool_tip = tip;
    }

    /// Number of rotary axes (the length of the rotary values).
    #[must_use]
    pub fn rotary_count(&self) -> usize {
        self.rotary.len()
    }

    /// The tool tip in table (part) coordinates for linear values `l` and rotary values `r`.
    #[must_use]
    pub fn forward(&self, l: &[f64], r: &[f64]) -> [f64; 3] {
        let turn = |p: [f64; 3], a: &Axis, ang: f64| {
            add(
                rotate(sub(p, a.offset), unit(a.effective_axis()), ang),
                a.offset,
            )
        };
        let mut p = self.tool_tip;
        for (a, ang) in self.rotary.iter().zip(r).filter(|(a, _)| !a.table) {
            p = turn(p, a, *ang);
        }
        for (a, v) in self.linear.iter().zip(l) {
            let d = unit(a.vector);
            p = add(p, [d[0] * v, d[1] * v, d[2] * v]);
        }
        for (a, ang) in self.rotary.iter().zip(r).filter(|(a, _)| a.table) {
            p = turn(p, a, *ang);
        }
        p
    }

    /// Solves the linear values for a tool tip `position` (part coordinates) with the rotary
    /// axes at `rotary` (missing values are 0).
    ///
    /// # Errors
    /// [`SolveError::NotFinite`] when a solved value is NaN or infinite.
    pub fn solve(&self, position: [f64; 3], rotary: &[f64]) -> Result<Pose, SolveError> {
        let r: Vec<f64> = (0..self.rotary.len())
            .map(|i| rotary.get(i).copied().unwrap_or(0.0))
            .collect();
        let n = self.linear.len();
        let zero = vec![0.0; n];
        let p0 = self.forward(&zero, &r);
        let mut cols = Vec::with_capacity(3);
        for i in 0..n {
            let mut l = zero.clone();
            l[i] = 1.0;
            cols.push(sub(self.forward(&l, &r), p0));
        }
        if n == 2 {
            cols.push(unit(cross(cols[0], cols[1])));
        }
        let x = solve3([cols[0], cols[1], cols[2]], sub(position, p0));
        if x.iter().any(|v| !v.is_finite()) {
            return Err(SolveError::NotFinite);
        }
        let mut values: Vec<f64> = x[..n].to_vec();
        values.extend(&r);
        let violations = self
            .limits()
            .iter()
            .zip(&values)
            .filter_map(|(l, v)| compute_value_violation(l, *v))
            .collect();
        Ok(Pose { values, violations })
    }
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn unit(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    [a[0] / l, a[1] / l, a[2] / l]
}

/// Solves `[c0 c1 c2] x = b` by Cramer's rule (non-finite for a singular matrix).
fn solve3(c: [[f64; 3]; 3], b: [f64; 3]) -> [f64; 3] {
    let det = |a: [f64; 3], b2: [f64; 3], c2: [f64; 3]| {
        a[0] * (b2[1] * c2[2] - b2[2] * c2[1]) - b2[0] * (a[1] * c2[2] - a[2] * c2[1])
            + c2[0] * (a[1] * b2[2] - a[2] * b2[1])
    };
    let d = det(c[0], c[1], c[2]);
    [
        det(b, c[1], c[2]) / d,
        det(c[0], b, c[2]) / d,
        det(c[0], c[1], b) / d,
    ]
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
            m.add_axis(Axis::linear(
                c,
                v,
                Some(Range::new(-100.0, 100.0, Actuator::Linear)),
            ))
            .unwrap();
        }
        m
    }

    #[test]
    fn three_axis_passthrough_and_overtravel() {
        let s = MachineSolver::new(&three_axis()).unwrap();
        assert_eq!(s.kind(), SolverKind::ThreeLinearPlusIk);
        let p = s.solve([1.0, 2.0, 3.0], &[]).unwrap();
        assert_eq!(p.values, vec![1.0, 2.0, 3.0]);
        assert!(p.violations.is_empty());
        let p = s.solve([150.0, 0.0, 0.0], &[]).unwrap();
        assert_eq!(p.violations.len(), 1);
        assert_eq!(p.violations[0].axis, "X");
        assert_eq!(s.axis_ordering()[2].0, "Z");
    }

    #[test]
    fn table_rotaries_and_tool_tip() {
        let mut m = three_axis();
        let mut c = Axis::rotary(true, [0.0, 0.0, 1.0], 2, None);
        c.offset = [1.0, 0.0, 0.0];
        m.add_axis(c).unwrap();
        let mut s = MachineSolver::new(&m).unwrap();
        // The solved linear values put the tip on the target in table coordinates.
        let r = [std::f64::consts::FRAC_PI_2];
        let pose = s.solve([2.0, 0.0, 5.0], &r).unwrap();
        let back = s.forward(&pose.values[..3], &r);
        for i in 0..3 {
            assert!((back[i] - [2.0, 0.0, 5.0][i]).abs() < 1e-12);
        }
        // Machine (1, -1) turned a quarter about the line through (1, 0) lands on (2, 0).
        assert!((pose.values[0] - 1.0).abs() < 1e-12 && (pose.values[1] + 1.0).abs() < 1e-12);
        assert_eq!(pose.values[3], r[0]);
        s.set_tool_tip([0.0, 0.0, -1.0]);
        assert!((s.solve([0.0; 3], &[0.0]).unwrap().values[2] - 1.0).abs() < 1e-12);
        // Missing rotary values stay at zero.
        assert_eq!(s.solve([0.0; 3], &[]).unwrap().values[3], 0.0);
    }

    #[test]
    fn head_rotary_moves_the_tip() {
        let mut m = three_axis();
        let mut b = Axis::rotary(false, [0.0, 1.0, 0.0], 1, None);
        b.offset = [0.0, 0.0, 2.0];
        m.add_axis(b).unwrap();
        let mut s = MachineSolver::new(&m).unwrap();
        s.set_tool_tip([0.0, 0.0, 0.0]);
        let r = [0.5];
        let pose = s.solve([3.0, 4.0, 5.0], &r).unwrap();
        let back = s.forward(&pose.values[..3], &r);
        assert!((back[0] - 3.0).abs() < 1e-12 && (back[2] - 5.0).abs() < 1e-12);
    }

    #[test]
    fn dependent_linear_axes_fail() {
        let mut m = MachineConfiguration::empty();
        m.add_axis(Axis::linear(0, [1.0, 0.0, 0.0], None)).unwrap();
        m.add_axis(Axis::linear(1, [1.0, 0.0, 0.0], None)).unwrap();
        m.add_axis(Axis::linear(2, [0.0, 0.0, 1.0], None)).unwrap();
        let s = MachineSolver::new(&m).unwrap();
        assert_eq!(
            s.solve([1.0, 1.0, 1.0], &[]).unwrap_err(),
            SolveError::NotFinite
        );
    }

    #[test]
    fn lathe_solver() {
        let mut m = MachineConfiguration::empty();
        m.add_axis(Axis::linear(0, [1.0, 0.0, 0.0], None)).unwrap();
        m.add_axis(Axis::linear(2, [0.0, 0.0, 1.0], None)).unwrap();
        m.add_axis(Axis::rotary(true, [0.0, 0.0, 1.0], 2, None))
            .unwrap();
        let s = MachineSolver::new(&m).unwrap();
        assert_eq!(s.kind(), SolverKind::TwoLinearPlus);
        // X is a plain displacement; the out-of-plane part is dropped; C is the given value.
        let p = s.solve([3.0, 7.0, -4.0], &[0.0]).unwrap();
        assert_eq!(p.values, vec![3.0, -4.0, 0.0]);
        let p = s.solve([3.0, 0.0, -4.0], &[0.25]).unwrap();
        assert_eq!(p.values[2], 0.25);
        // With C turned the target leaves the X-Z plane; the out-of-plane part is dropped and
        // X is the projection onto the turned X direction.
        assert!((p.values[0] - 3.0 * 0.25f64.cos()).abs() < 1e-12);
        assert!((p.values[1] + 4.0).abs() < 1e-12);
        assert_eq!(
            MachineSolver::new(&MachineConfiguration::empty()).unwrap_err(),
            SolveError::UnsupportedMachine
        );
    }
}
