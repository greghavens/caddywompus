//! Dimension variables: distances whose value is a variable of the system's equation
//! system.
//!
//! Before every solve the variables are sorted into determined ones and free ones. A
//! variable named by no equation is a plain parameter; a linear system of equations that
//! determines every variable is solved directly; either way those variables count as
//! constants for this solve, and a distance they drive is a plain distance at the
//! variable's value. A distance driven by a variable that stays free is solved with the
//! variable as an extra unknown, and the equations then join the solve as rows. An
//! equation system none of whose free variables drives a distance is solved on its own.
//! After the solve the variables get their constant flags back; a failed solve also puts
//! their values back.

use super::{ConstraintSystem, SolverError};
use crate::constraints::Constraint2D;
use crate::equations::{DeterminedStatus, EquationSystem, VarId};

/// The variables' values and constant flags before the solve.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Saved {
    values: Vec<f64>,
    constant: Vec<bool>,
}

impl ConstraintSystem {
    /// The equation system the dimension variables live in.
    #[must_use]
    pub fn equations(&self) -> &EquationSystem {
        &self.equations
    }

    /// The equation system, for creating variables and adding equations.
    pub fn equations_mut(&mut self) -> &mut EquationSystem {
        &mut self.equations
    }

    /// Lets variable `var` of the equation system drive the value of distance `id` (an
    /// unsigned point-point distance, a point-line distance or a signed point-line
    /// distance), or detaches it (`None`).
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for another constraint or an unknown variable.
    pub fn set_dimension_variable(
        &mut self,
        id: usize,
        var: Option<VarId>,
    ) -> Result<(), SolverError> {
        match self.constraint(id) {
            Some(
                Constraint2D::PointPointDistance { signed: false, .. }
                | Constraint2D::PointLineDistance { .. }
                | Constraint2D::SignedPointLineDistance { .. },
            ) => {}
            _ => return Err(SolverError::InvalidHandle),
        }
        match var {
            Some(v) if v >= self.equations.variable_count() => {
                return Err(SolverError::InvalidHandle);
            }
            Some(v) => {
                self.dim_vars.insert(id, v);
            }
            None => {
                self.dim_vars.remove(&id);
            }
        }
        Ok(())
    }

    /// The dimension variable driving constraint `id`.
    #[must_use]
    pub fn dimension_variable(&self, id: usize) -> Option<VarId> {
        self.dim_vars.get(&id).copied()
    }

    /// The pre-solve pass over the dimension variables (see the module docs).
    pub(super) fn prepare_dimensions(&mut self) {
        self.dims_in_solve = false;
        if self.equations.variable_count() == 0 {
            return;
        }
        let lin = self.tol.linear_tolerance();
        self.equations.set_linear_tolerance(lin);
        if self.dims_saved.is_none() {
            let n = self.equations.variable_count();
            self.dims_saved = Some(Saved {
                values: (0..n)
                    .map(|v| self.equations.value(v).unwrap_or(0.0))
                    .collect(),
                constant: (0..n).map(|v| self.equations.is_constant(v)).collect(),
            });
        }
        loop {
            let mut changed = false;
            for v in self.equations.free_variables() {
                if !self.equations.in_equation(v) {
                    self.equations.set_constant(v, true);
                    changed = true;
                }
            }
            if self.equations.solve_determined(true) == DeterminedStatus::Unique {
                for v in self.equations.free_variables() {
                    self.equations.set_constant(v, true);
                }
            }
            if !changed {
                break;
            }
        }
        let active: Vec<usize> = self
            .constraints
            .iter()
            .filter(|(h, _)| h.active)
            .map(|(h, _)| h.id)
            .collect();
        self.dims_in_solve = self.dim_vars.iter().any(|(id, &v)| {
            active.contains(id) && !self.modes.contains_key(id) && !self.equations.is_constant(v)
        });
        if !self.dims_in_solve {
            self.equations.solve();
        }
    }

    /// The post-solve pass: the constant flags come back, and after a failed solve the
    /// values too.
    pub(super) fn finish_dimensions(&mut self, solved: bool) {
        self.dims_in_solve = false;
        let Some(saved) = self.dims_saved.take() else {
            return;
        };
        for (v, (&value, &constant)) in saved.values.iter().zip(&saved.constant).enumerate() {
            if !solved {
                self.equations.set_value(v, value);
            }
            self.equations.set_constant(v, constant);
        }
    }

    /// The form distance `id` is solved in while a dimension variable drives it: at the
    /// variable's value while the variable counts as a constant, with the variable as an
    /// unknown otherwise. `None` for a constraint no variable drives, or one whose
    /// at-most or at-least mode takes precedence.
    pub(super) fn dimensioned(&self, id: usize, c: &Constraint2D) -> Option<Constraint2D> {
        if self.modes.contains_key(&id) {
            return None;
        }
        let &var = self.dim_vars.get(&id)?;
        if self.equations.is_constant(var) {
            let mut c = c.clone();
            *c.value_mut()? = self.equations.value(var)?;
            return Some(c);
        }
        Some(match c.clone() {
            Constraint2D::PointPointDistance {
                geom,
                local1,
                local2,
                signed: false,
                ..
            } => Constraint2D::PointPointVarDistance {
                geom,
                local1,
                local2,
                var,
            },
            Constraint2D::PointLineDistance {
                geom,
                point,
                point_body,
                line1,
                line1_body,
                line2,
                line2_body,
                ..
            } => Constraint2D::PointLineVarDistance {
                geom,
                point,
                point_body,
                line1,
                line1_body,
                line2,
                line2_body,
                var,
            },
            Constraint2D::SignedPointLineDistance {
                geom,
                point,
                line1,
                line2,
                ..
            } => Constraint2D::SignedPointLineVarDistance {
                geom,
                point,
                line1,
                line2,
                var,
            },
            _ => return None,
        })
    }
}
