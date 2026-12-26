//! Dimension variables: distances whose value is a variable of an equation system.
//!
//! A distance's variable comes from the host's equation system, or from the system's own
//! one: an offset of two circles always gets a variable of its own (shared with its
//! partner offset when it has one), which no equation names.
//!
//! Before every solve the variables are sorted into determined ones and free ones. A
//! variable that no equation names and that never drove a distance is a plain
//! parameter; a variable that drives a distance of the same kind between the same two
//! leaf bodies as a variable already counting as a constant copies its value; a linear
//! system of equations that determines every variable is solved directly. Those
//! variables count as constants for this solve, and a distance they drive is an equal
//! distance at the variable's value. A free variable that no equation names and that
//! drives a single constraint only measures it: the constraint sits out the solve and
//! the variable takes its measure after a successful solve (an offset measures zero). A
//! constraint driven by any other free variable is solved with the variable as an extra
//! unknown, and that variable's equations then join the solve as rows. An equation
//! system none of whose free variables drives a constraint is solved on its own. After
//! the solve the variables get their constant flags back; a failed solve also puts their
//! values back.

use super::{ConstraintSystem, SolverError};
use crate::constraints::{Constraint2D, DimVar, DistanceMode};
use crate::equations::{DeterminedStatus, EquationSystem, VarId};

/// One value for the host's equation system and one for the system's own.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct PerSystem<T> {
    pub(super) host: T,
    pub(super) own: T,
}

impl PerSystem<Vec<f64>> {
    /// The value of variable `d`.
    pub(super) fn read(&self, d: DimVar) -> f64 {
        let (values, v) = match d {
            DimVar::Host(v) => (&self.host, v),
            DimVar::Own(v) => (&self.own, v),
        };
        values.get(v).copied().unwrap_or(0.0)
    }

    /// Sets the value of variable `d`.
    pub(super) fn write(&mut self, d: DimVar, x: f64) {
        let (values, v) = match d {
            DimVar::Host(v) => (&mut self.host, v),
            DimVar::Own(v) => (&mut self.own, v),
        };
        if let Some(slot) = values.get_mut(v) {
            *slot = x;
        }
    }
}

/// A bound on a dimension variable, from an at-most or at-least distance the variable
/// drives. A free variable's bound is a row of the solve; a constant variable that
/// breaks its bound only fails the solve's final check.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Limit {
    pub(super) var: DimVar,
    pub(super) mode: DistanceMode,
    pub(super) bound: f64,
    /// The variable counts as a constant: no row, only the final check.
    pub(super) check_only: bool,
}

impl Limit {
    /// The limit's error at variable value `x`: `x − bound` while the bound is broken
    /// by at least `1e-9`, zero otherwise.
    pub(super) fn error(&self, x: f64) -> f64 {
        let e = x - self.bound;
        if e.abs() < 1e-9 {
            return 0.0;
        }
        match self.mode {
            DistanceMode::AtMost if e <= 0.0 => 0.0,
            DistanceMode::AtLeast if e >= 0.0 => 0.0,
            _ => e,
        }
    }
}

/// The variables' values and constant flags before the solve.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Saved {
    values: Vec<f64>,
    constant: Vec<bool>,
}

impl Saved {
    fn of(eqs: &EquationSystem) -> Self {
        let n = eqs.variable_count();
        Self {
            values: (0..n).map(|v| eqs.value(v).unwrap_or(0.0)).collect(),
            constant: (0..n).map(|v| eqs.is_constant(v)).collect(),
        }
    }

    /// Puts the constant flags back, and the values too after a failed solve.
    fn restore(&self, eqs: &mut EquationSystem, solved: bool) {
        for (v, (&value, &constant)) in self.values.iter().zip(&self.constant).enumerate() {
            if !solved {
                eqs.set_value(v, value);
            }
            eqs.set_constant(v, constant);
        }
    }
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

    /// The system's own equation system: the variables it creates for offsets.
    #[must_use]
    pub fn own_equations(&self) -> &EquationSystem {
        &self.own_equations
    }

    /// The system's own equation system, for setting an offset variable's value or
    /// constant flag.
    pub fn own_equations_mut(&mut self) -> &mut EquationSystem {
        &mut self.own_equations
    }

    /// Lets variable `var` of the equation system drive the value of distance `id` (an
    /// unsigned point-point distance, a point-line distance, a signed point-line distance
    /// or the gap of a line-circle tangency), or detaches it (`None`).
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
                | Constraint2D::SignedPointLineDistance { .. }
                | Constraint2D::TangentLineCircle { .. },
            ) => {}
            _ => return Err(SolverError::InvalidHandle),
        }
        match var {
            Some(v) if v >= self.equations.variable_count() => {
                return Err(SolverError::InvalidHandle);
            }
            Some(v) => {
                self.attach_dim(id, DimVar::Host(v));
            }
            None => {
                self.dim_vars.remove(&id);
            }
        }
        Ok(())
    }

    /// The dimension variable driving constraint `id`.
    #[must_use]
    pub fn dimension_variable(&self, id: usize) -> Option<DimVar> {
        self.dim_vars.get(&id).copied()
    }

    /// Gives offset `id` its variable: the variable of constraint `partner` when given,
    /// otherwise a new variable of the system's own equation system holding `value`.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] when `partner` has no dimension variable.
    pub(super) fn attach_offset_variable(
        &mut self,
        id: usize,
        value: f64,
        partner: Option<usize>,
    ) -> Result<(), SolverError> {
        let var = match partner {
            Some(p) => self
                .dim_vars
                .get(&p)
                .copied()
                .ok_or(SolverError::InvalidHandle)?,
            None => {
                let name = format!("v{}", self.own_equations.variable_count());
                let (v, _) = self.own_equations.create_variable(&name, 0.0);
                self.own_equations.set_value(v, value);
                DimVar::Own(v)
            }
        };
        self.attach_dim(id, var);
        Ok(())
    }

    /// Lets `var` drive constraint `id`, keeping the order in which variables first
    /// drove a constraint.
    fn attach_dim(&mut self, id: usize, var: DimVar) {
        self.mark_dim_drives(var);
        if !self.dim_order.contains(&var) {
            self.dim_order.push(var);
        }
        self.dim_vars.insert(id, var);
    }

    fn system(&self, d: DimVar) -> (&EquationSystem, VarId) {
        match d {
            DimVar::Host(v) => (&self.equations, v),
            DimVar::Own(v) => (&self.own_equations, v),
        }
    }

    fn system_mut(&mut self, d: DimVar) -> (&mut EquationSystem, VarId) {
        match d {
            DimVar::Host(v) => (&mut self.equations, v),
            DimVar::Own(v) => (&mut self.own_equations, v),
        }
    }

    /// The value of dimension variable `d`.
    pub(super) fn dim_value(&self, d: DimVar) -> f64 {
        let (e, v) = self.system(d);
        e.value(v).unwrap_or(0.0)
    }

    /// Sets the value of dimension variable `d`.
    pub(super) fn set_dim_value(&mut self, d: DimVar, x: f64) {
        let (e, v) = self.system_mut(d);
        e.set_value(v, x);
    }

    pub(super) fn dim_constant(&self, d: DimVar) -> bool {
        let (e, v) = self.system(d);
        e.is_constant(v)
    }

    fn set_dim_constant(&mut self, d: DimVar, constant: bool) {
        let (e, v) = self.system_mut(d);
        e.set_constant(v, constant);
    }

    fn mark_dim_drives(&mut self, d: DimVar) {
        let (e, v) = self.system_mut(d);
        e.mark_drives(v);
    }

    /// Every variable of both equation systems, the host's first.
    fn all_dims(&self) -> Vec<DimVar> {
        (0..self.equations.variable_count())
            .map(DimVar::Host)
            .chain((0..self.own_equations.variable_count()).map(DimVar::Own))
            .collect()
    }

    /// The free variables of both equation systems, the host's first.
    fn free_dims(&self) -> Vec<DimVar> {
        self.equations
            .free_variables()
            .into_iter()
            .map(DimVar::Host)
            .chain(
                self.own_equations
                    .free_variables()
                    .into_iter()
                    .map(DimVar::Own),
            )
            .collect()
    }

    /// The pre-solve pass: settle what can be settled, then decide what joins the solve.
    pub(super) fn prepare_dimensions(&mut self) {
        self.dims_in_solve = PerSystem::default();
        if self.equations.variable_count() == 0 && self.own_equations.variable_count() == 0 {
            return;
        }
        let lin = self.tol.linear_tolerance();
        self.equations.set_linear_tolerance(lin);
        self.own_equations.set_linear_tolerance(lin);
        if self.dims_saved.is_none() {
            self.dims_saved = Some(PerSystem {
                host: Saved::of(&self.equations),
                own: Saved::of(&self.own_equations),
            });
        }
        loop {
            let mut changed = false;
            for v in self.free_dims() {
                let (e, i) = self.system(v);
                if (!e.in_equation(i) && !e.drives(i))
                    || self.copy_same_kind(v)
                    || self.settle_from_geometry(v)
                {
                    self.set_dim_constant(v, true);
                    changed = true;
                }
            }
            for eqs in [&mut self.equations, &mut self.own_equations] {
                if eqs.solve_determined(true) == DeterminedStatus::Unique {
                    for v in eqs.free_variables() {
                        eqs.set_constant(v, true);
                    }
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
        // A free variable no equation names that drives one constraint only measures it:
        // the constraint sits out the solve and the variable takes its measure after.
        self.dim_reference = self
            .dim_vars
            .iter()
            .filter(|&(_, &v)| {
                let (e, i) = self.system(v);
                !e.is_constant(i)
                    && !e.in_equation(i)
                    && self.dim_vars.values().filter(|&&w| w == v).count() == 1
            })
            .map(|(&id, _)| id)
            .collect();
        // An at-most or at-least distance that is not a reference: a free variable's
        // distance is solved as an equal one with the bound on the variable; a constant
        // variable that breaks the bound fails the final check.
        let mut limits = Vec::new();
        for &v in &self.dim_order {
            for (&id, _) in self.dim_vars.iter().filter(|&(_, &w)| w == v) {
                let Some(&(mode, bound)) = self.modes.get(&id) else {
                    continue;
                };
                if self.dim_reference.contains(&id) {
                    continue;
                }
                let limit = Limit {
                    var: v,
                    mode,
                    bound,
                    check_only: self.dim_constant(v),
                };
                if !limit.check_only || limit.error(self.dim_value(v)) != 0.0 {
                    limits.push(limit);
                }
            }
        }
        self.dim_limits = limits;
        // A driven pattern's free variable joins too.
        let pattern_vars = self.pattern_vars();
        let joins = |own: bool| {
            self.dim_vars.iter().any(|(id, &v)| {
                matches!(v, DimVar::Own(_)) == own
                    && active.contains(id)
                    && !self.dim_reference.contains(id)
                    && !self.dim_constant(v)
            }) || pattern_vars
                .iter()
                .any(|&v| matches!(v, DimVar::Own(_)) == own && !self.dim_constant(v))
        };
        self.dims_in_solve = PerSystem {
            host: joins(false),
            own: joins(true),
        };
        if !self.dims_in_solve.host {
            self.equations.solve();
        }
        if !self.dims_in_solve.own {
            self.own_equations.solve();
        }
    }

    /// The post-solve pass: the constant flags come back, and after a failed solve the
    /// values too.
    pub(super) fn finish_dimensions(&mut self, solved: bool) {
        self.dims_in_solve = PerSystem::default();
        self.dim_limits.clear();
        let reference = std::mem::take(&mut self.dim_reference);
        let Some(saved) = self.dims_saved.take() else {
            return;
        };
        saved.host.restore(&mut self.equations, solved);
        saved.own.restore(&mut self.own_equations, solved);
        if solved {
            for id in reference {
                if let (Some(&v), Some(m)) = (
                    self.dim_vars.get(&id),
                    self.constraint(id).and_then(|c| self.measure(c)),
                ) {
                    self.set_dim_value(v, m);
                }
            }
        }
    }

    /// The final check of the variable bounds at the variable values `dims`.
    pub(super) fn limits_met(&self, dims: &PerSystem<Vec<f64>>) -> bool {
        self.dim_limits
            .iter()
            .all(|l| l.error(dims.read(l.var)) == 0.0)
    }

    /// Whether constraint `id` sits out the current solve (a reference constraint without
    /// an at-most or at-least mode).
    pub(super) fn dimension_disabled(&self, id: usize) -> bool {
        self.dim_reference.contains(&id) && !self.modes.contains_key(&id)
    }

    /// The current measure of a distance: the point-point or point-line distance, or the
    /// signed distance (positive on the left of the line). An offset measures zero.
    fn measure(&self, c: &Constraint2D) -> Option<f64> {
        let st = self.state();
        let ctx = st.ctx();
        let pt = |b: usize, l: crate::constraints::Local| {
            crate::constraints::Ctx::<f64>::pose(&ctx, b).point(l)
        };
        match c {
            Constraint2D::PointPointDistance {
                geom,
                local1,
                local2,
                ..
            } => Some(
                pt(geom.body_b?, *local2)
                    .minus(pt(geom.body_a?, *local1))
                    .len(),
            ),
            Constraint2D::PointLineDistance {
                point,
                point_body,
                line1,
                line1_body,
                line2,
                line2_body,
                ..
            } => {
                let p = pt(*point_body, *point);
                let l1 = pt(*line1_body, *line1);
                let u = pt(*line2_body, *line2).minus(l1).unit();
                Some(p.minus(l1).cross(u).abs())
            }
            Constraint2D::SignedPointLineDistance {
                geom,
                point,
                line1,
                line2,
                ..
            } => {
                let (a, b) = (geom.body_a?, geom.body_b?);
                let p = pt(a, *point);
                let l1 = pt(b, *line1);
                let u = pt(b, *line2).minus(l1).unit();
                Some(u.cross(p.minus(l1)))
            }
            Constraint2D::OffsetCircles { .. } => Some(0.0),
            // A tangency measures the signed distance from the line of the circle's point
            // nearest it.
            Constraint2D::TangentLineCircle {
                geom, line1, line2, ..
            } => {
                let (lb, cb) = (geom.body_a?, geom.body_b?);
                let l1 = pt(lb, *line1);
                let u = pt(lb, *line2).minus(l1).unit();
                let c = pt(cb, crate::constraints::Local::pt(0.0, 0.0));
                let foot = l1.plus(u.scale(c.minus(l1).dot(u)));
                let near = c.plus(foot.minus(c).unit().scale(self.radius(cb).unwrap_or(0.0)));
                Some(u.cross(near.minus(l1)))
            }
            _ => None,
        }
    }

    /// The two bodies a distance measures between (the point's and the line's).
    fn measured_pair(c: &Constraint2D) -> Option<(usize, usize)> {
        match c {
            Constraint2D::PointLineDistance {
                point_body,
                line1_body,
                ..
            } => Some((*point_body, *line1_body)),
            other => {
                let g = other.geom();
                Some((g.body_a?, g.body_b?))
            }
        }
    }

    /// Whether `body` sits in a body group (a body inside a group is not a leaf body).
    fn grouped(&self, body: usize) -> bool {
        self.groups
            .iter()
            .flatten()
            .any(|g| g.bodies.contains(&body))
    }

    /// The geometry rules for free variable `v`, over the active distances it drives in
    /// turn: a distance between two grounded bodies gives `v` its measure; otherwise a
    /// distance duplicated by another active constraint between the same two bodies gives
    /// `v` that constraint's value — a plain equal point-point distance between the same
    /// two points, a point-point distance whose variable counts as a constant, or (for a
    /// signed point-line distance) a plain equal signed point-line distance from the same
    /// point to a collinear line.
    fn settle_from_geometry(&mut self, v: DimVar) -> bool {
        let lin = self.tol.linear_tolerance();
        let st = self.state();
        let ctx = st.ctx();
        let pt = |b: usize, l: crate::constraints::Local| {
            crate::constraints::Ctx::<f64>::pose(&ctx, b).point(l)
        };
        let same = |a: crate::geom::V2<f64>, b: crate::geom::V2<f64>| {
            let d = a.minus(b);
            d.x * d.x + d.y * d.y <= lin * lin
        };
        let driven: Vec<usize> = self
            .dim_vars
            .iter()
            .filter(|&(_, &w)| w == v)
            .map(|(&id, _)| id)
            .collect();
        for id in driven {
            let Some((h, c)) = self.constraints.iter().find(|(h, _)| h.id == id) else {
                continue;
            };
            if !h.active {
                continue;
            }
            let Some((b14, b15)) = Self::measured_pair(c) else {
                continue;
            };
            if self.bodies.get(b14).is_some_and(|b| b.grounded)
                && self.bodies.get(b15).is_some_and(|b| b.grounded)
            {
                if let Some(m) = self.measure(c) {
                    self.set_dim_value(v, m);
                    return true;
                }
                continue;
            }
            if b14 == b15 {
                continue;
            }
            for (h2, c2) in &self.constraints {
                if h2.id == id || !h2.active || self.modes.contains_key(&h2.id) {
                    continue;
                }
                let Some((p, q)) = Self::measured_pair(c2) else {
                    continue;
                };
                let other = if p == b14 {
                    q
                } else if q == b14 {
                    p
                } else {
                    continue;
                };
                if other != b15 {
                    continue;
                }
                let var2 = self.dim_vars.get(&h2.id).copied();
                let copied = match (c, c2) {
                    (
                        Constraint2D::PointPointDistance {
                            geom: g1,
                            local1: a1,
                            local2: a2,
                            signed: false,
                            ..
                        }
                        | Constraint2D::SignedPointLineDistance {
                            geom: g1,
                            point: a1,
                            line1: a2,
                            ..
                        },
                        Constraint2D::PointPointDistance {
                            geom: g2,
                            local1: c1,
                            local2: c2l,
                            signed: false,
                            value,
                            ..
                        },
                    ) => match var2 {
                        None if matches!(c, Constraint2D::PointPointDistance { .. }) => {
                            let (x1, x2) =
                                (pt(g1.body_a.unwrap(), *a1), pt(g1.body_b.unwrap(), *a2));
                            let on14 = |b: usize, l| (b == b14).then(|| pt(b, l));
                            let (y14, y15) = match (g2.body_a, g2.body_b) {
                                (Some(ba), Some(bb)) if ba == b14 => {
                                    (on14(ba, *c1), Some(pt(bb, *c2l)))
                                }
                                (Some(ba), Some(bb)) => (on14(bb, *c2l), Some(pt(ba, *c1))),
                                _ => (None, None),
                            };
                            let (x14, x15) = if g1.body_a == Some(b14) {
                                (x1, x2)
                            } else {
                                (x2, x1)
                            };
                            (y14.is_some_and(|y| same(x14, y)) && y15.is_some_and(|y| same(x15, y)))
                                .then_some(*value)
                        }
                        Some(w) if self.dim_constant(w) => Some(self.dim_value(w)),
                        _ => None,
                    },
                    (
                        Constraint2D::SignedPointLineDistance {
                            geom: g1,
                            point: a,
                            line1: l1,
                            line2: l2,
                            ..
                        },
                        Constraint2D::SignedPointLineDistance {
                            geom: g2,
                            point: b,
                            line1: m1,
                            line2: m2,
                            value,
                        },
                    ) if var2.is_none() => {
                        let (Some(pa), Some(la), Some(pb), Some(lb)) =
                            (g1.body_a, g1.body_b, g2.body_a, g2.body_b)
                        else {
                            continue;
                        };
                        let (x, y) = (pt(pa, *a), pt(pb, *b));
                        let (o1, o2) = (pt(la, *l1), pt(la, *l2));
                        let (n1, n2) = (pt(lb, *m1), pt(lb, *m2));
                        let (u, w) = (o2.minus(o1).unit(), n2.minus(n1).unit());
                        // Parallel: the unit directions, the second turned into the first's
                        // half-plane, differ by at most the angular tolerance.
                        let w = if u.dot(w) < 0.0 { w.scale(-1.0) } else { w };
                        let parallel = u.minus(w).len() <= self.tol.angular_tolerance();
                        let on = w.cross(o1.minus(n1)).abs() <= lin;
                        (same(x, y) && parallel && on).then_some(*value)
                    }
                    _ => None,
                };
                if let Some(value) = copied {
                    self.set_dim_value(v, value);
                    return true;
                }
            }
        }
        false
    }

    /// The copy rule for free variable `v`: when another variable that counts as a
    /// constant drives an active distance of the same kind between the same two leaf
    /// bodies as an active distance `v` drives, `v` takes that variable's value.
    fn copy_same_kind(&mut self, v: DimVar) -> bool {
        let driven = |var: DimVar| -> Vec<(&'static str, (usize, usize))> {
            self.dim_vars
                .iter()
                .filter(|&(_, &w)| w == var)
                .filter_map(|(&id, _)| {
                    let (h, c) = self.constraints.iter().find(|(h, _)| h.id == id)?;
                    if !h.active {
                        return None;
                    }
                    let (a, b) = Self::measured_pair(c)?;
                    (!self.grouped(a) && !self.grouped(b)).then_some((c.kind_name(), (a, b)))
                })
                .collect()
        };
        let mine = driven(v);
        if mine.is_empty() {
            return false;
        }
        for w in self.all_dims() {
            if w == v || !self.dim_constant(w) {
                continue;
            }
            let theirs = driven(w);
            let hit = mine.iter().any(|(k, (a, b))| {
                theirs
                    .iter()
                    .any(|(k2, (c, d))| k == k2 && ((a == c && b == d) || (a == d && b == c)))
            });
            if hit {
                let value = self.dim_value(w);
                self.set_dim_value(v, value);
                return true;
            }
        }
        false
    }

    /// The form distance `id` is solved in while a dimension variable drives it: at the
    /// variable's value while the variable counts as a constant, with the variable as an
    /// unknown otherwise. `None` for a constraint no variable drives, a reference
    /// distance, or a free variable's distance with an at-most or at-least mode.
    pub(super) fn dimensioned(&self, id: usize, c: &Constraint2D) -> Option<Constraint2D> {
        let &var = self.dim_vars.get(&id)?;
        if self.dim_constant(var) {
            // A variable that counts as a constant gives the distance its value, as an
            // equal distance whatever its mode.
            let mut c = c.clone();
            *c.value_mut()? = self.dim_value(var);
            return Some(c);
        }
        if self.dim_reference.contains(&id) {
            return None;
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
            // A tangency keeps its form: its build reads the variable; the gap is the
            // variable's value.
            c @ Constraint2D::TangentLineCircle { .. } => {
                let mut c = c;
                *c.value_mut()? = self.dim_value(var);
                c
            }
            Constraint2D::OffsetCircles { geom, swap, .. } => {
                Constraint2D::OffsetCirclesVar { geom, swap, var }
            }
            _ => return None,
        })
    }
}
