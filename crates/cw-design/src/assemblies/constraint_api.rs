//! The assembly constraint API (design-structure.md §13): `AssemblyConstraintSets`,
//! `AssemblyConstraintSet`, `AssemblyConstraints` and `AssemblyConstraint`.
//!
//! `AssemblyConstraintSets.add` checks every definition: its entities must be readable
//! and of a kind the definition takes, the pair must be one the constraint supports, a
//! flip only where it means something, the two entities on different occurrences, and the
//! values must evaluate. Each failure is code 3 and nothing is created. The edits of an
//! existing constraint (`add`, `redefine`, `deleteMe`, the flip and entity setters) need
//! the set rolled back first in a parametric design; renaming the set does not.

use super::api::AssemblyKey;
use super::constraint::{
    CenteredPlane, CenteredSide, ConstraintDefinition, ConstraintSetInput, ConstraintType,
    DefinitionKind,
};
use super::constraint_record::{AddConstraint, ConstraintFlag, ConstraintOp, LimitSpec};
use super::constraint_solve::{
    align_flippable, align_prim, align_supported, centered_prim, tangent_prim, tangent_supported,
};
use super::geometry::spec_context;
use super::record::AssemblyOp;
use super::store::{
    AssemblyKind, ConstraintRecord, ConstraintSetRecord, StoredCentered, StoredDefinition,
};
use crate::construction::ConstructionEntity;
use crate::construction::definition::{RefSpec, SlotUnit};
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::types::{ComponentKey, OccurrencePath, ParamKey, ValueInput};

/// An assembly constraint of a set.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ConstraintKey {
    pub(crate) design: u64,
    pub(crate) set: u64,
    pub(crate) id: u64,
}

/// The definition of an existing constraint (`isTemporary` false): its entities and flip,
/// and its value and limits as model parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct ConstraintView {
    /// `constraintType`.
    pub constraint_type: ConstraintType,
    /// `entityOne` (the first plane of a midplane side for a centered definition).
    pub entity_one: ConstructionEntity,
    /// `entityTwo`.
    pub entity_two: ConstructionEntity,
    /// `angleReferenceEntity`.
    pub reference: Option<ConstructionEntity>,
    /// `isFlipped`.
    pub is_flipped: bool,
    /// `isAllFaces` of a tangent definition.
    pub is_all_faces: bool,
    /// `offset` or `angle`.
    pub value: Option<ParamKey>,
    /// `constraintLimits.minimum`.
    pub minimum: Option<ParamKey>,
    /// `constraintLimits.maximum`.
    pub maximum: Option<ParamKey>,
    /// `isMinimumValueEnabled`.
    pub minimum_enabled: bool,
    /// `isMaximumValueEnabled`.
    pub maximum_enabled: bool,
    /// `isRestValue`.
    pub rest: bool,
}

fn bad(message: &str) -> DesignError {
    DesignError::bad_call(message.to_owned())
}

fn gone() -> DesignError {
    DesignError::deleted("the assembly constraint no longer exists")
}

impl Design {
    /// `AssemblyConstraintSets.createInput()`.
    #[must_use]
    pub fn create_constraint_set_input(&self) -> ConstraintSetInput {
        ConstraintSetInput::default()
    }

    /// `AssemblyConstraintCenteredPlaneDefinition.create(planeOne, planeTwo)` (profiles
    /// only in a parametric design).
    ///
    /// # Errors
    /// As [`CenteredPlane::create`].
    pub fn create_centered_plane(
        &self,
        plane_one: Option<&ConstructionEntity>,
        plane_two: Option<&ConstructionEntity>,
    ) -> DesignResult<CenteredPlane> {
        CenteredPlane::create(plane_one, plane_two, self.state.parametric())
    }

    /// The world classification of a reference by a rule.
    fn classify(
        &self,
        r: &RefSpec,
        rule: fn(&crate::construction::compute::Geo) -> Option<super::constraint_solve::Prim>,
    ) -> DesignResult<super::constraint_solve::Prim> {
        let g = self
            .state
            .resolve_ref(r, None)
            .ok_or_else(|| bad("an entity cannot be read"))?;
        rule(&g).ok_or_else(|| bad("the geometry cannot be used by this constraint"))
    }

    /// The expression of a limit value (0 when enabled without a value).
    fn limit_text(
        &self,
        enabled: bool,
        v: Option<&ValueInput>,
        unit: SlotUnit,
    ) -> DesignResult<String> {
        if !enabled {
            return Ok(String::new());
        }
        self.checked_expression(v, unit)
    }

    /// The expression of a value, refused (code 3) when it does not evaluate.
    fn checked_expression(&self, v: Option<&ValueInput>, unit: SlotUnit) -> DesignResult<String> {
        let text = self.expression_of(v, unit)?;
        crate::construction::record::evaluate(&self.state, &text, unit)
            .map_err(|_| bad("the value does not evaluate"))?;
        Ok(text)
    }

    /// Checks a definition and gives its stored form.
    fn stored_constraint(&self, d: &ConstraintDefinition) -> DesignResult<AddConstraint> {
        let parametric = self.state.parametric();
        let mut value = None;
        let mut limits = LimitSpec::default();
        let definition = match &d.kind {
            DefinitionKind::Align {
                one,
                two,
                offset,
                limits: l,
            } => {
                let (a, b) = (self.ref_spec(one)?, self.ref_spec(two)?);
                let (pa, pb) = (
                    self.classify(&a, align_prim)?,
                    self.classify(&b, align_prim)?,
                );
                if !align_supported(&pa, &pb) {
                    return Err(bad("the two entities cannot be aligned"));
                }
                if d.flipped && !align_flippable(&pa, &pb) {
                    return Err(bad("this alignment cannot be flipped"));
                }
                value = Some(self.checked_expression(Some(offset), SlotUnit::Length)?);
                limits = LimitSpec {
                    minimum_enabled: l.minimum_enabled,
                    maximum_enabled: l.maximum_enabled,
                    rest: l.rest,
                    minimum: self.limit_text(
                        l.minimum_enabled,
                        l.minimum.as_ref(),
                        SlotUnit::Length,
                    )?,
                    maximum: self.limit_text(
                        l.maximum_enabled,
                        l.maximum.as_ref(),
                        SlotUnit::Length,
                    )?,
                };
                StoredDefinition::Align { one: a, two: b }
            }
            DefinitionKind::Angle {
                one,
                two,
                reference,
                angle,
                limits: l,
            } => {
                let (a, b) = (self.ref_spec(one)?, self.ref_spec(two)?);
                for r in [&a, &b] {
                    if self.classify(r, align_prim)?.direction().is_none() {
                        return Err(bad("an angle needs two directions"));
                    }
                }
                let reference = match reference {
                    Some(e) => {
                        let r = self.ref_spec(e)?;
                        if self.classify(&r, align_prim)?.direction().is_none() {
                            return Err(bad("the reference must define an axis"));
                        }
                        let on = spec_context(&r);
                        if parametric {
                            if !on.is_empty() && on == spec_context(&a) {
                                return Err(bad(
                                    "the reference must not be on entity one's occurrence",
                                ));
                            }
                        } else if on != spec_context(&b) {
                            return Err(bad("the reference must be on entity two's occurrence"));
                        }
                        Some(r)
                    }
                    None => None,
                };
                value = Some(self.checked_expression(Some(angle), SlotUnit::Angle)?);
                limits = LimitSpec {
                    minimum_enabled: l.minimum_enabled,
                    maximum_enabled: l.maximum_enabled,
                    rest: l.rest,
                    minimum: self.limit_text(
                        l.minimum_enabled,
                        l.minimum.as_ref(),
                        SlotUnit::Angle,
                    )?,
                    maximum: self.limit_text(
                        l.maximum_enabled,
                        l.maximum.as_ref(),
                        SlotUnit::Angle,
                    )?,
                };
                StoredDefinition::Angle {
                    one: a,
                    two: b,
                    reference,
                }
            }
            DefinitionKind::Centered { one, two } => {
                let both_mid = matches!(
                    (one, two),
                    (CenteredSide::Midplane(_), CenteredSide::Midplane(_))
                );
                let side = |s: &CenteredSide| -> DesignResult<StoredCentered> {
                    Ok(match s {
                        CenteredSide::Midplane(m) => {
                            if !parametric
                                && [&m.plane_one, &m.plane_two]
                                    .iter()
                                    .any(|p| matches!(p, ConstructionEntity::Profile(_)))
                            {
                                return Err(bad(
                                    "profiles are only accepted in a parametric design",
                                ));
                            }
                            if both_mid
                                && [&m.plane_one, &m.plane_two]
                                    .iter()
                                    .any(|p| !matches!(p, ConstructionEntity::Face(_)))
                            {
                                return Err(bad("two midplanes need four planar faces"));
                            }
                            let (a, b) =
                                (self.ref_spec(&m.plane_one)?, self.ref_spec(&m.plane_two)?);
                            if spec_context(&a) != spec_context(&b) {
                                return Err(bad("the two planes must be in the same component"));
                            }
                            for r in [&a, &b] {
                                let g = self
                                    .state
                                    .resolve_ref(r, None)
                                    .ok_or_else(|| bad("an entity cannot be read"))?;
                                if g.plane().is_none() {
                                    return Err(bad("a midplane needs two planes"));
                                }
                            }
                            StoredCentered::Midplane {
                                one: a,
                                two: b,
                                bias: m.bias,
                            }
                        }
                        CenteredSide::Single(e) => {
                            let r = self.ref_spec(e)?;
                            self.classify(&r, centered_prim)?;
                            StoredCentered::Single(r)
                        }
                    })
                };
                StoredDefinition::Centered {
                    one: side(one)?,
                    two: side(two)?,
                }
            }
            DefinitionKind::Tangent {
                one,
                two,
                all_faces,
            } => {
                let (a, b) = (self.ref_spec(one)?, self.ref_spec(two)?);
                if *all_faces {
                    if !matches!(
                        (one, two),
                        (ConstructionEntity::Face(_), ConstructionEntity::Face(_))
                    ) {
                        return Err(bad("all tangent faces need two faces"));
                    }
                    if d.flipped {
                        return Err(bad("all tangent faces cannot be flipped"));
                    }
                } else {
                    let (pa, pb) = (
                        self.classify(&a, tangent_prim)?,
                        self.classify(&b, tangent_prim)?,
                    );
                    if !tangent_supported(&pa, &pb) {
                        return Err(bad("the two entities cannot be tangent"));
                    }
                }
                StoredDefinition::Tangent {
                    one: a,
                    two: b,
                    all_faces: *all_faces,
                }
            }
        };
        let (a, b) = definition.sides();
        let (ca, cb) = (spec_context(a), spec_context(b));
        if !ca.is_empty() && ca == cb {
            return Err(bad("the two entities are on the same occurrence"));
        }
        Ok(AddConstraint {
            definition,
            name: d.name.clone(),
            flipped: d.flipped,
            value,
            limits,
            bias: d.bias,
        })
    }

    /// `AssemblyConstraintSets.add(input)`.
    ///
    /// # Errors
    /// Code 3 for a null input, an input without definitions, or a definition that is
    /// refused (see the module notes).
    pub fn add_constraint_set(
        &mut self,
        component: ComponentKey,
        input: Option<&ConstraintSetInput>,
    ) -> DesignResult<AssemblyKey> {
        api(|| {
            let component = self.component_index(component)?;
            let input = input.ok_or_else(|| bad("invalid argument input"))?;
            if input.definitions.count() == 0 {
                return Err(bad("the input has no definitions"));
            }
            let constraints = input
                .definitions
                .as_slice()
                .iter()
                .map(|d| self.stored_constraint(d))
                .collect::<DesignResult<Vec<_>>>()?;
            // Every occurrence must be held by the same component.
            let holders: Vec<u64> = constraints
                .iter()
                .flat_map(|c| {
                    let (a, b) = c.definition.sides();
                    [spec_context(a), spec_context(b)]
                })
                .filter_map(|p| {
                    p.first()
                        .and_then(|o| self.state.occurrences.get(o))
                        .map(|o| o.parent)
                })
                .collect();
            if holders.windows(2).any(|w| w[0] != w[1]) {
                return Err(bad("the occurrences belong to different components"));
            }
            let index = self.state.next_index;
            self.commit(
                "Assembly Constraint",
                true,
                vec![Op::Assembly(AssemblyOp::Constraint(ConstraintOp::AddSet {
                    component,
                    constraints,
                }))],
            )?;
            Ok(self.assembly_key(index))
        })
    }

    /// `Component.assemblyConstraintSets`: the live sets in timeline order.
    ///
    /// # Errors
    /// Code 3 for a foreign component.
    pub fn constraint_sets(&self, component: ComponentKey) -> DesignResult<Vec<AssemblyKey>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self
                .owned(c, &[AssemblyKind::ConstraintSet])
                .into_iter()
                .map(|i| self.assembly_key(i))
                .collect())
        })
    }

    fn set_record(&self, k: &AssemblyKey) -> DesignResult<&ConstraintSetRecord> {
        let i = self.assembly_index(k, &[AssemblyKind::ConstraintSet])?;
        Ok(&self.state.assemblies.sets[&i])
    }

    /// `primaryOccurrence`: entity one's occurrence of the first constraint (`None` for
    /// root geometry).
    ///
    /// # Errors
    /// Code 4 for a deleted set.
    pub fn constraint_set_primary_occurrence(
        &self,
        k: &AssemblyKey,
    ) -> DesignResult<Option<OccurrencePath>> {
        api(|| {
            let s = self.set_record(k)?;
            Ok(self
                .state
                .set_occurrences(s)
                .first()
                .and_then(|p| self.occurrence_path(p)))
        })
    }

    /// `secondaryOccurrences`: every entity two's occurrence in order, without repeats.
    ///
    /// # Errors
    /// Code 4 for a deleted set.
    pub fn constraint_set_secondary_occurrences(
        &self,
        k: &AssemblyKey,
    ) -> DesignResult<Vec<OccurrencePath>> {
        api(|| {
            let s = self.set_record(k)?;
            Ok(self
                .state
                .set_occurrences(s)
                .iter()
                .skip(1)
                .filter_map(|p| self.occurrence_path(p))
                .collect())
        })
    }

    /// `AssemblyConstraintSet.name` setter: no roll-back check.
    ///
    /// # Errors
    /// Code 3 for a null or empty name; code 4 for a deleted set.
    pub fn set_constraint_set_name(
        &mut self,
        k: &AssemblyKey,
        name: Option<&str>,
    ) -> DesignResult<bool> {
        api(|| {
            let i = self.assembly_index(k, &[AssemblyKind::ConstraintSet])?;
            let name = name.ok_or_else(|| bad("invalid argument name"))?;
            self.rename_assembly(i, name)
        })
    }

    /// `AssemblyConstraintSet.isLightBulbOn`.
    ///
    /// # Errors
    /// Code 4 for a deleted set.
    pub fn constraint_set_light_bulb(&self, k: &AssemblyKey) -> DesignResult<bool> {
        api(|| Ok(self.set_record(k)?.light_bulb))
    }

    /// `AssemblyConstraintSet.isLightBulbOn` setter.
    ///
    /// # Errors
    /// Code 4 for a deleted set.
    pub fn set_constraint_set_light_bulb(
        &mut self,
        k: &AssemblyKey,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            if self.set_record(k)?.light_bulb == on {
                return Ok(true);
            }
            self.commit(
                "visibility",
                true,
                vec![Op::Assembly(AssemblyOp::Constraint(ConstraintOp::SetBulb(
                    k.index, on,
                )))],
            )?;
            Ok(true)
        })
    }

    /// `AssemblyConstraintSet.assemblyConstraints`.
    ///
    /// # Errors
    /// Code 4 for a deleted set.
    pub fn constraint_set_constraints(&self, k: &AssemblyKey) -> DesignResult<Vec<ConstraintKey>> {
        api(|| {
            let s = self.set_record(k)?;
            Ok(s.constraints
                .iter()
                .map(|c| ConstraintKey {
                    design: self.state.uid,
                    set: k.index,
                    id: c.id,
                })
                .collect())
        })
    }

    /// `AssemblyConstraints.itemByName` (`None` when absent).
    ///
    /// # Errors
    /// Code 3 for a null name; code 4 for a deleted set.
    pub fn constraint_by_name(
        &self,
        k: &AssemblyKey,
        name: Option<&str>,
    ) -> DesignResult<Option<ConstraintKey>> {
        api(|| {
            let name = name.ok_or_else(|| bad("invalid argument name"))?;
            let s = self.set_record(k)?;
            Ok(s.constraints
                .iter()
                .find(|c| c.name == name)
                .map(|c| ConstraintKey {
                    design: self.state.uid,
                    set: k.index,
                    id: c.id,
                }))
        })
    }

    fn constraint_record(&self, c: ConstraintKey) -> DesignResult<&ConstraintRecord> {
        if c.design != self.state.uid {
            return Err(bad("the constraint belongs to another design"));
        }
        self.state
            .assemblies
            .sets
            .get(&c.set)
            .and_then(|s| s.constraints.iter().find(|x| x.id == c.id))
            .ok_or_else(gone)
    }

    /// `AssemblyConstraints.add(definition)` (roll back to before the set first).
    ///
    /// # Errors
    /// Code 3 for a null or refused definition or when not rolled back; code 4 for a
    /// deleted set.
    pub fn add_constraint(
        &mut self,
        k: &AssemblyKey,
        definition: Option<&ConstraintDefinition>,
    ) -> DesignResult<ConstraintKey> {
        api(|| {
            let i = self.assembly_index(k, &[AssemblyKind::ConstraintSet])?;
            let d = definition.ok_or_else(|| bad("invalid argument definition"))?;
            self.assembly_gate(i)?;
            let stored = self.stored_constraint(d)?;
            let id = self.state.assemblies.sets[&i].next_id;
            self.commit(
                "Assembly Constraint",
                true,
                vec![Op::Assembly(AssemblyOp::Constraint(ConstraintOp::Add(
                    i,
                    Box::new(stored),
                )))],
            )?;
            Ok(ConstraintKey {
                design: self.state.uid,
                set: i,
                id,
            })
        })
    }

    /// `AssemblyConstraint.redefine(definition)` (roll back first).
    ///
    /// # Errors
    /// Code 3 for a null or refused definition or when not rolled back; code 4 for a
    /// deleted constraint.
    pub fn redefine_constraint(
        &mut self,
        c: ConstraintKey,
        definition: Option<&ConstraintDefinition>,
    ) -> DesignResult<bool> {
        api(|| {
            self.constraint_record(c)?;
            let d = definition.ok_or_else(|| bad("invalid argument definition"))?;
            self.assembly_gate(c.set)?;
            let stored = self.stored_constraint(d)?;
            self.commit(
                "Edit Assembly Constraint",
                true,
                vec![Op::Assembly(AssemblyOp::Constraint(
                    ConstraintOp::Redefine(c.set, c.id, Box::new(stored)),
                ))],
            )?;
            Ok(true)
        })
    }

    /// `AssemblyConstraint.deleteMe()` (roll back first).
    ///
    /// # Errors
    /// Code 3 when not rolled back; code 4 for a deleted constraint.
    pub fn delete_constraint(&mut self, c: ConstraintKey) -> DesignResult<bool> {
        api(|| {
            self.constraint_record(c)?;
            self.assembly_gate(c.set)?;
            self.commit(
                "delete",
                true,
                vec![Op::Assembly(AssemblyOp::Constraint(ConstraintOp::Delete(
                    c.set, c.id,
                )))],
            )?;
            Ok(true)
        })
    }

    /// `AssemblyConstraint.name`.
    ///
    /// # Errors
    /// Code 4 for a deleted constraint.
    pub fn constraint_name(&self, c: ConstraintKey) -> DesignResult<String> {
        api(|| Ok(self.constraint_record(c)?.name.clone()))
    }

    /// `AssemblyConstraint.name` setter.
    ///
    /// # Errors
    /// Code 3 for an empty name; code 4 for a deleted constraint.
    pub fn set_constraint_name(&mut self, c: ConstraintKey, name: &str) -> DesignResult<bool> {
        api(|| {
            self.constraint_record(c)?;
            if name.is_empty() {
                return Err(bad("a name must not be empty"));
            }
            self.commit(
                "rename",
                true,
                vec![Op::Assembly(AssemblyOp::Constraint(ConstraintOp::Rename(
                    c.set,
                    c.id,
                    name.to_owned(),
                )))],
            )?;
            Ok(true)
        })
    }

    fn constraint_flag(
        &mut self,
        c: ConstraintKey,
        flag: ConstraintFlag,
        on: bool,
    ) -> DesignResult<bool> {
        let r = self.constraint_record(c)?;
        let now = match flag {
            ConstraintFlag::Suppressed => r.suppressed,
            ConstraintFlag::LightBulb => r.light_bulb,
        };
        if now == on {
            return Ok(true);
        }
        self.commit(
            "Edit Assembly Constraint",
            true,
            vec![Op::Assembly(AssemblyOp::Constraint(ConstraintOp::SetFlag(
                c.set, c.id, flag, on,
            )))],
        )?;
        Ok(true)
    }

    /// `AssemblyConstraint.isSuppressed`.
    ///
    /// # Errors
    /// Code 4 for a deleted constraint.
    pub fn constraint_is_suppressed(&self, c: ConstraintKey) -> DesignResult<bool> {
        api(|| Ok(self.constraint_record(c)?.suppressed))
    }

    /// `AssemblyConstraint.isSuppressed` setter.
    ///
    /// # Errors
    /// Code 4 for a deleted constraint.
    pub fn set_constraint_is_suppressed(
        &mut self,
        c: ConstraintKey,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| self.constraint_flag(c, ConstraintFlag::Suppressed, on))
    }

    /// `AssemblyConstraint.isLightBulbOn`.
    ///
    /// # Errors
    /// Code 4 for a deleted constraint.
    pub fn constraint_light_bulb(&self, c: ConstraintKey) -> DesignResult<bool> {
        api(|| Ok(self.constraint_record(c)?.light_bulb))
    }

    /// `AssemblyConstraint.isLightBulbOn` setter.
    ///
    /// # Errors
    /// Code 4 for a deleted constraint.
    pub fn set_constraint_light_bulb(&mut self, c: ConstraintKey, on: bool) -> DesignResult<bool> {
        api(|| self.constraint_flag(c, ConstraintFlag::LightBulb, on))
    }

    /// `AssemblyConstraint.parentAssemblyConstraintSet`.
    ///
    /// # Errors
    /// Code 4 for a deleted constraint.
    pub fn constraint_parent_set(&self, c: ConstraintKey) -> DesignResult<AssemblyKey> {
        api(|| {
            self.constraint_record(c)?;
            Ok(self.assembly_key(c.set))
        })
    }

    /// `AssemblyConstraint.definition`: the definition of an existing constraint.
    ///
    /// # Errors
    /// Code 4 for a deleted constraint.
    pub fn constraint_definition(&self, c: ConstraintKey) -> DesignResult<ConstraintView> {
        api(|| {
            let r = self.constraint_record(c)?;
            let key = |p: Option<u64>| p.map(|p| self.state.param_key(p));
            let (one, two) = r.definition.sides();
            let (constraint_type, reference, all_faces) = match &r.definition {
                StoredDefinition::Align { .. } => (ConstraintType::Align, None, false),
                StoredDefinition::Angle { reference, .. } => (
                    ConstraintType::Angle,
                    reference.as_ref().map(|x| self.ref_entity(x)),
                    false,
                ),
                StoredDefinition::Centered { .. } => (ConstraintType::Centered, None, false),
                StoredDefinition::Tangent { all_faces, .. } => {
                    (ConstraintType::Tangent, None, *all_faces)
                }
            };
            Ok(ConstraintView {
                constraint_type,
                entity_one: self.ref_entity(one),
                entity_two: self.ref_entity(two),
                reference,
                is_flipped: r.flipped,
                is_all_faces: all_faces,
                value: key(r.value),
                minimum: key(r.limits.minimum),
                maximum: key(r.limits.maximum),
                minimum_enabled: r.limits.minimum_enabled,
                maximum_enabled: r.limits.maximum_enabled,
                rest: r.limits.rest,
            })
        })
    }

    /// The request form of an existing constraint, with its current values.
    fn current_constraint(&self, r: &ConstraintRecord) -> AddConstraint {
        let text = |p: Option<u64>| {
            p.and_then(|p| self.state.params.param(p))
                .map(|x| x.expression().to_owned())
                .unwrap_or_default()
        };
        AddConstraint {
            definition: r.definition.clone(),
            name: Some(r.name.clone()),
            flipped: r.flipped,
            value: r.value.map(|p| text(Some(p))),
            limits: LimitSpec {
                minimum_enabled: r.limits.minimum_enabled,
                maximum_enabled: r.limits.maximum_enabled,
                rest: r.limits.rest,
                minimum: text(r.limits.minimum),
                maximum: text(r.limits.maximum),
            },
            bias: r.bias,
        }
    }

    /// `isFlipped` setter of an existing constraint's definition (roll back first).
    ///
    /// # Errors
    /// Code 3 when not rolled back or for a flip the pair does not take; code 4 for a
    /// deleted constraint.
    pub fn set_constraint_is_flipped(&mut self, c: ConstraintKey, on: bool) -> DesignResult<bool> {
        api(|| {
            let r = self.constraint_record(c)?.clone();
            self.assembly_gate(c.set)?;
            if r.flipped == on {
                return Ok(true);
            }
            if let StoredDefinition::Align { one, two } = &r.definition
                && on
            {
                let (a, b) = (
                    self.classify(one, align_prim)?,
                    self.classify(two, align_prim)?,
                );
                if !align_flippable(&a, &b) {
                    return Err(bad("this alignment cannot be flipped"));
                }
            }
            let mut add = self.current_constraint(&r);
            add.flipped = on;
            self.commit(
                "Edit Assembly Constraint",
                true,
                vec![Op::Assembly(AssemblyOp::Constraint(
                    ConstraintOp::Redefine(c.set, c.id, Box::new(add)),
                ))],
            )?;
            Ok(true)
        })
    }

    /// `offsetValue` / `angleValue` setter on an existing constraint: refused, these
    /// values belong to temporary definitions only.
    ///
    /// # Errors
    /// Always code 3 (code 4 for a deleted constraint).
    pub fn set_constraint_value_input(
        &mut self,
        c: ConstraintKey,
        _value: &ValueInput,
    ) -> DesignResult<bool> {
        api(|| {
            self.constraint_record(c)?;
            Err(bad(
                "the value of an existing constraint is set through its parameter",
            ))
        })
    }
}
