//! The history operations of assembly constraint sets and their part in the assembly
//! solve (design-structure.md §13).
//!
//! A set is a timeline entry in a parametric design and a plain record in a direct one.
//! Each constraint keeps its definition as references, its flip, suppression and light
//! bulb, and the model parameters of its value (`Offset` for align, `Angle` for angle) and
//! of its enabled limits ("Minimum Offset", "Maximum Angle" ...). In the solve each
//! unsuppressed constraint of a live set adds the rows of its relation between the
//! occurrences its entities are on; a value with an enabled limit is free inside the
//! limits.

use serde::{Deserialize, Serialize};

use super::constraint_solve::{
    Prim, align_prim, align_residual, align_rows, angle_residual, angle_rows, centered_prim,
    centered_residual, centered_rows, tangent_prim, tangent_residual, tangent_rows,
};
use super::geometry::spec_context;
use super::record::real_text;
use super::store::{
    AssemblyKind, ConstraintLimits, ConstraintRecord, ConstraintSetRecord, StoredCentered,
    StoredDefinition,
};
use crate::construction::compute::Geo;
use crate::construction::definition::{RefSpec, SlotUnit};
use crate::error::{DesignError, DesignResult};
use crate::events::DesignEvent;
use crate::health::ComputeStatus;
use crate::matrix;
use crate::state::State;
use crate::types::Transform;

/// The warning of a constraint whose geometry cannot be read (the last good geometry
/// is used).
pub const GEOMETRY_MISSING: &str = "CONSTRAINT_GEOMETRY_MISSING";

/// The limits of a constraint as a request gives them.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LimitSpec {
    /// `isMinimumValueEnabled`.
    pub minimum_enabled: bool,
    /// `isMaximumValueEnabled`.
    pub maximum_enabled: bool,
    /// `isRestValue`.
    pub rest: bool,
    /// The minimum's expression.
    pub minimum: String,
    /// The maximum's expression.
    pub maximum: String,
}

/// One constraint as a request gives it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AddConstraint {
    /// The definition.
    pub definition: StoredDefinition,
    /// An explicit name.
    pub name: Option<String>,
    /// `isFlipped`.
    pub flipped: bool,
    /// The expression of the offset or angle.
    pub value: Option<String>,
    /// The limits.
    pub limits: LimitSpec,
    /// The bias points.
    pub bias: Option<([f64; 3], [f64; 3])>,
}

/// A flag of one constraint.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ConstraintFlag {
    /// `isSuppressed`.
    Suppressed,
    /// `isLightBulbOn`.
    LightBulb,
}

/// The operations of assembly constraint sets.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ConstraintOp {
    /// Creates a set with its constraints.
    AddSet {
        /// The owning component.
        component: u64,
        /// The constraints in order.
        constraints: Vec<AddConstraint>,
    },
    /// Adds a constraint to a set.
    Add(u64, Box<AddConstraint>),
    /// Redefines a constraint of a set.
    Redefine(u64, u64, Box<AddConstraint>),
    /// Deletes a constraint of a set.
    Delete(u64, u64),
    /// Sets a flag of a constraint.
    SetFlag(u64, u64, ConstraintFlag, bool),
    /// Renames a constraint.
    Rename(u64, u64, String),
    /// Sets a set's light bulb.
    SetBulb(u64, bool),
}

/// The value roles of an align and an angle constraint and of their limits.
const OFFSET_ROLES: [&str; 3] = ["Offset", "Minimum Offset", "Maximum Offset"];
const ANGLE_ROLES: [&str; 3] = ["Angle", "Minimum Angle", "Maximum Angle"];

/// The roles and unit of a definition's value parameters, `None` without a value.
const fn value_roles(d: &StoredDefinition) -> Option<(&'static [&'static str; 3], SlotUnit)> {
    match d {
        StoredDefinition::Align { .. } => Some((&OFFSET_ROLES, SlotUnit::Length)),
        StoredDefinition::Angle { .. } => Some((&ANGLE_ROLES, SlotUnit::Angle)),
        _ => None,
    }
}

/// One side of a constraint in the solve: its slot and its primitive in the slot's space.
struct Placed {
    slot: Option<usize>,
    prim: Prim,
}

impl Placed {
    fn at(&self, placements: &[Transform]) -> Prim {
        match self.slot {
            Some(s) => self.prim.transformed(&placements[s]),
            None => self.prim.clone(),
        }
    }
}

/// What a constraint relation compares.
enum Kind {
    Align {
        flipped: bool,
    },
    Angle {
        reference: Option<Placed>,
        flipped: bool,
    },
    Centered,
    Tangent {
        flipped: bool,
    },
}

/// A constraint ready for the solve.
pub(crate) struct ConstraintRelation {
    one: Placed,
    two: Placed,
    kind: Kind,
    /// The value, or the scalar that holds it with its limits.
    value: f64,
    scalar: Option<(usize, Option<f64>, Option<f64>)>,
}

impl ConstraintRelation {
    /// The rows of the relation (plus one for a limited value).
    pub fn rows(&self) -> usize {
        let base = match &self.kind {
            Kind::Align { .. } => align_rows(&self.one.prim, &self.two.prim),
            Kind::Angle { reference, .. } => angle_rows(reference.is_some()),
            Kind::Centered => centered_rows(&self.two.prim),
            Kind::Tangent { .. } => tangent_rows(&self.one.prim, &self.two.prim),
        };
        base + usize::from(self.scalar.is_some())
    }

    /// Writes the rows.
    pub fn residual(&self, placements: &[Transform], values: &[f64], out: &mut [f64]) {
        let a = self.one.at(placements);
        let b = self.two.at(placements);
        let v = self.scalar.map_or(self.value, |(i, _, _)| values[i]);
        let n = out.len() - usize::from(self.scalar.is_some());
        let (rows, extra) = out.split_at_mut(n);
        match &self.kind {
            Kind::Align { flipped } => align_residual(&a, &b, v, *flipped, rows),
            Kind::Angle { reference, flipped } => {
                let r = reference.as_ref().map(|r| r.at(placements));
                angle_residual(&a, &b, r.as_ref(), v, *flipped, rows);
            }
            Kind::Centered => centered_residual(&a, &b, rows),
            Kind::Tangent { flipped } => tangent_residual(&a, &b, *flipped, rows),
        }
        if let Some((_, lo, hi)) = self.scalar {
            extra[0] = lo.map_or(0.0, |m| (m - v).max(0.0)) + hi.map_or(0.0, |m| (v - m).max(0.0));
        }
    }
}

impl State {
    /// The occurrence paths of a set's constraints: entity one's of the first, then
    /// every entity two's in order, without repeats (`primaryOccurrence` first).
    pub(crate) fn set_occurrences(&self, set: &ConstraintSetRecord) -> Vec<Vec<u64>> {
        let mut out: Vec<Vec<u64>> = Vec::new();
        if let Some(first) = set.constraints.first() {
            out.push(spec_context(first.definition.sides().0));
        }
        for c in &set.constraints {
            let p = spec_context(c.definition.sides().1);
            if !out.contains(&p) {
                out.push(p);
            }
        }
        out
    }

    /// The model parameters of a new constraint's value and enabled limits.
    fn constraint_parameters(
        &mut self,
        entry: u64,
        a: &AddConstraint,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<(Option<u64>, ConstraintLimits)> {
        let mut limits = ConstraintLimits {
            minimum_enabled: a.limits.minimum_enabled,
            maximum_enabled: a.limits.maximum_enabled,
            rest: a.limits.rest,
            ..ConstraintLimits::default()
        };
        let Some((roles, unit)) = value_roles(&a.definition) else {
            return Ok((None, limits));
        };
        let value_text = a
            .value
            .clone()
            .unwrap_or_else(|| real_text(self, 0.0, unit, 1));
        let value = self.new_model_parameter(entry, roles[0], &value_text, unit, events)?;
        if a.limits.minimum_enabled {
            limits.minimum =
                Some(self.new_model_parameter(entry, roles[1], &a.limits.minimum, unit, events)?);
        }
        if a.limits.maximum_enabled {
            limits.maximum =
                Some(self.new_model_parameter(entry, roles[2], &a.limits.maximum, unit, events)?);
        }
        self.write_through();
        Ok((Some(value), limits))
    }

    fn new_constraint(
        &mut self,
        entry: u64,
        id: u64,
        default_number: usize,
        a: &AddConstraint,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<ConstraintRecord> {
        let (value, limits) = self.constraint_parameters(entry, a, events)?;
        Ok(ConstraintRecord {
            id,
            name: a
                .name
                .clone()
                .filter(|n| !n.is_empty())
                .unwrap_or_else(|| format!("Constraint {default_number}")),
            definition: a.definition.clone(),
            flipped: a.flipped,
            suppressed: false,
            light_bulb: true,
            value,
            limits,
            bias: a.bias,
        })
    }

    /// Drops the parameters of a constraint.
    fn drop_constraint_parameters(&mut self, c: &ConstraintRecord) {
        for p in [c.value, c.limits.minimum, c.limits.maximum]
            .into_iter()
            .flatten()
        {
            self.drop_assembly_parameter(p);
        }
    }

    /// Applies one constraint operation.
    pub(crate) fn apply_constraint_op(
        &mut self,
        op: &ConstraintOp,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let missing = || DesignError::internal("the assembly constraint does not exist");
        match op {
            ConstraintOp::AddSet {
                component,
                constraints,
            } => {
                let index =
                    self.new_relation_index(AssemblyKind::ConstraintSet, *component, events)?;
                let n = self.relation_number(*component);
                let mut records = Vec::new();
                for (k, a) in constraints.iter().enumerate() {
                    records.push(self.new_constraint(index, k as u64, k + 1, a, events)?);
                }
                // A set of one constraint is named like it.
                let name = match records.as_slice() {
                    [one] => one.name.clone(),
                    _ => format!("Constraint Set {n}"),
                };
                self.assemblies.sets.insert(
                    index,
                    ConstraintSetRecord {
                        component: *component,
                        name,
                        next_id: records.len() as u64,
                        constraints: records,
                        light_bulb: true,
                    },
                );
                self.relation_added(index);
            }
            ConstraintOp::Add(set, a) => {
                let id = self.assemblies.sets.get(set).ok_or_else(missing)?.next_id;
                let c = self.new_constraint(*set, id, 1, a, events)?;
                let s = self.assemblies.sets.get_mut(set).ok_or_else(missing)?;
                s.next_id += 1;
                s.constraints.push(c);
                self.relation_changed(*set);
            }
            ConstraintOp::Redefine(set, id, a) => {
                let old = self
                    .assemblies
                    .sets
                    .get(set)
                    .and_then(|s| s.constraints.iter().find(|c| c.id == *id))
                    .cloned()
                    .ok_or_else(missing)?;
                self.drop_constraint_parameters(&old);
                let mut c = self.new_constraint(*set, *id, 1, a, events)?;
                c.name = a.name.clone().filter(|n| !n.is_empty()).unwrap_or(old.name);
                c.suppressed = old.suppressed;
                c.light_bulb = old.light_bulb;
                let s = self.assemblies.sets.get_mut(set).ok_or_else(missing)?;
                if let Some(slot) = s.constraints.iter_mut().find(|x| x.id == *id) {
                    *slot = c;
                }
                self.relation_changed(*set);
            }
            ConstraintOp::Delete(set, id) => {
                let s = self.assemblies.sets.get_mut(set).ok_or_else(missing)?;
                let at = s
                    .constraints
                    .iter()
                    .position(|c| c.id == *id)
                    .ok_or_else(missing)?;
                let c = s.constraints.remove(at);
                self.drop_constraint_parameters(&c);
                self.relation_changed(*set);
            }
            ConstraintOp::SetFlag(set, id, flag, on) => {
                let c = self
                    .assemblies
                    .sets
                    .get_mut(set)
                    .and_then(|s| s.constraints.iter_mut().find(|c| c.id == *id))
                    .ok_or_else(missing)?;
                match flag {
                    ConstraintFlag::Suppressed => c.suppressed = *on,
                    ConstraintFlag::LightBulb => c.light_bulb = *on,
                }
                if *flag == ConstraintFlag::Suppressed {
                    self.relation_changed(*set);
                }
            }
            ConstraintOp::Rename(set, id, name) => {
                let c = self
                    .assemblies
                    .sets
                    .get_mut(set)
                    .and_then(|s| s.constraints.iter_mut().find(|c| c.id == *id))
                    .ok_or_else(missing)?;
                c.name.clone_from(name);
            }
            ConstraintOp::SetBulb(set, on) => {
                self.assemblies
                    .sets
                    .get_mut(set)
                    .ok_or_else(missing)?
                    .light_bulb = *on;
            }
        }
        Ok(())
    }

    /// A reference's geometry in the space of the occurrence path `moving` (the root
    /// context when it is empty).
    fn geometry_in(&self, r: &RefSpec, moving: &[u64]) -> Option<Geo> {
        let world = self.resolve_ref(r, None)?;
        if moving.is_empty() {
            return Some(world);
        }
        let inv = matrix::inverse(&self.path_transform(moving)?)?;
        Some(crate::construction::record::transform_geo(world, &inv))
    }

    /// The primitive of a reference in the space of the moving path of its occurrence,
    /// with that path.
    fn placed_prim(
        &self,
        owner: &[u64],
        r: &RefSpec,
        classify: fn(&Geo) -> Option<Prim>,
    ) -> Option<(Vec<u64>, Prim)> {
        let full: Vec<u64> = owner.iter().chain(&spec_context(r)).copied().collect();
        let moving = self.moving_path_of(&full);
        let g = self.geometry_in(r, &moving)?;
        Some((moving, classify(&g)?))
    }

    /// The midplane of a centered side in the space of its moving path.
    fn placed_side(&self, owner: &[u64], side: &StoredCentered) -> Option<(Vec<u64>, Prim)> {
        match side {
            StoredCentered::Single(r) => self.placed_prim(owner, r, centered_prim),
            StoredCentered::Midplane { one, two, .. } => {
                let full: Vec<u64> = owner.iter().chain(&spec_context(one)).copied().collect();
                let moving = self.moving_path_of(&full);
                let a = self.geometry_in(one, &moving)?.plane()?;
                let b = self.geometry_in(two, &moving)?.plane()?;
                let m = crate::assemblies::geometry::mid_plane(&a, &b).unwrap_or(a);
                Some((
                    moving,
                    Prim::Plane {
                        origin: m.origin,
                        normal: crate::properties::solid::unit(m.normal())?,
                    },
                ))
            }
        }
    }

    /// The constraint relations of a set for the solve, in each instance of its
    /// component. `slot_of` gives the solve slot of a moving path; `scalar` adds a free
    /// value and returns its index.
    pub(crate) fn constraint_relations(
        &self,
        index: u64,
        owners: &[Vec<u64>],
        slot_of: &mut dyn FnMut(&[u64]) -> Option<usize>,
        scalar: &mut dyn FnMut(f64) -> usize,
        statuses: &mut Vec<ComputeStatus>,
    ) -> Vec<ConstraintRelation> {
        let Some(set) = self.assemblies.sets.get(&index) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for owner in owners {
            for c in set.constraints.iter().filter(|c| !c.suppressed) {
                let value = c.value.and_then(|p| self.params.value(p)).unwrap_or(0.0);
                let classify = match c.definition {
                    StoredDefinition::Tangent { .. } => tangent_prim,
                    _ => align_prim,
                };
                let (one, two) = match &c.definition {
                    StoredDefinition::Centered { one, two } => {
                        // The midplane side first.
                        let (m, o) = if matches!(one, StoredCentered::Midplane { .. }) {
                            (one, two)
                        } else {
                            (two, one)
                        };
                        (self.placed_side(owner, m), self.placed_side(owner, o))
                    }
                    d => {
                        let (a, b) = d.sides();
                        (
                            self.placed_prim(owner, a, classify),
                            self.placed_prim(owner, b, classify),
                        )
                    }
                };
                let (Some((pa, a)), Some((pb, b))) = (one, two) else {
                    statuses.push(ComputeStatus::warning(GEOMETRY_MISSING));
                    continue;
                };
                let kind = match &c.definition {
                    StoredDefinition::Align { .. } => Kind::Align { flipped: c.flipped },
                    StoredDefinition::Angle { reference, .. } => Kind::Angle {
                        reference: reference.as_ref().and_then(|r| {
                            let (p, prim) = self.placed_prim(owner, r, align_prim)?;
                            Some(Placed {
                                slot: slot_of(&p),
                                prim,
                            })
                        }),
                        flipped: c.flipped,
                    },
                    StoredDefinition::Centered { .. } => Kind::Centered,
                    StoredDefinition::Tangent { .. } => Kind::Tangent { flipped: c.flipped },
                };
                let limited = c.limits.minimum_enabled || c.limits.maximum_enabled;
                let read = |p: Option<u64>| p.and_then(|p| self.params.value(p));
                let scalar = limited.then(|| {
                    (
                        scalar(value),
                        read(c.limits.minimum),
                        read(c.limits.maximum),
                    )
                });
                out.push(ConstraintRelation {
                    one: Placed {
                        slot: slot_of(&pa),
                        prim: a,
                    },
                    two: Placed {
                        slot: slot_of(&pb),
                        prim: b,
                    },
                    kind,
                    value,
                    scalar,
                });
            }
        }
        out
    }
}
