//! Local study attachment to solids owned by a design document.
use crate::{
    Simulations, Studies, Study,
    enums::{StudyResultStates, StudyTypes},
    error::{ErrorCode, SimError},
    materials::Material,
    reference::{BrepEntities, EntityRegistry},
    results::MeshDb,
};
use cw_brep::BRepBody;
use std::collections::{BTreeMap, BTreeSet};

/// A solid in setup coordinates and its identity across rebuilds.
pub struct DesignSolid {
    /// Creation feature, output ordinal and occurrence path.
    pub key: String,
    /// Changes with geometry, placement or design material.
    pub revision: u64,
    /// Geometry in centimetres.
    pub body: BRepBody,
    /// Physical properties in simulation units, when assigned.
    pub material: Option<Material>,
}

fn bad(message: &str) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

impl Simulations {
    /// Reattach native solids after opening a document or regenerating its timeline.
    /// Returns selection tables in the caller's body order. Body numbers stay
    /// reserved through deletion so a support cannot jump to the next solid.
    ///
    /// # Errors
    /// Missing or repeated identity, or exhaustion of body identifiers.
    pub fn attach_design(
        &mut self,
        solids: Vec<DesignSolid>,
    ) -> Result<Vec<BrepEntities>, SimError> {
        let mut keys = BTreeSet::new();
        for s in &solids {
            if s.key.is_empty() || !keys.insert(&s.key) {
                return Err(bad("expected distinct solid identifiers"));
            }
        }
        let mut registry = EntityRegistry::new();
        registry.bindings = self.registry.bindings.clone();
        let mut next = self
            .registry
            .bodies
            .iter()
            .chain(&self.registry.deleted_bodies)
            .copied()
            .max();
        let mut tables = Vec::with_capacity(solids.len());
        let mut changed = false;
        for s in solids {
            let id = if let Some(&(id, revision)) = registry.bindings.get(&s.key) {
                changed |= revision != s.revision;
                id
            } else {
                let id = match next {
                    Some(id) => id
                        .checked_add(1)
                        .ok_or_else(|| bad("no remaining simulation body ids"))?,
                    None => 0,
                };
                next = Some(id);
                id
            };
            registry.bindings.insert(s.key, (id, s.revision));
            registry.bodies.insert(id);
            registry.models.insert(id, 0);
            registry.next_entity.insert(id, 1);
            tables.push(registry.attach_brep(id, s.body));
            if let Some(material) = s.material {
                registry.set_design_material(id, material);
            }
        }
        changed |= registry.bodies != self.registry.bodies;
        registry.deleted_bodies = self
            .registry
            .deleted_bodies
            .union(&self.registry.bodies)
            .filter(|id| !registry.bodies.contains(id))
            .copied()
            .collect();
        if registry.bodies.len() > 1 {
            registry.mark_model_assembly(0);
        }
        self.registry = registry;
        for s in &mut self.studies {
            if !s.is_deleted() {
                s.material_assignments_mut().sync(&self.registry);
                if changed {
                    invalidate(s);
                }
            }
        }
        Ok(tables)
    }

    /// Entities of the current design, used for selection and precheck.
    #[must_use]
    pub const fn entities(&self) -> &EntityRegistry {
        &self.registry
    }

    /// The active study's position in the document collection.
    #[must_use]
    pub fn active_index(&self) -> Option<usize> {
        self.studies
            .iter()
            .filter(|s| !s.is_deleted())
            .position(Study::is_active)
    }

    /// Create and activate a study for the current design.
    ///
    /// # Errors
    /// No registered bodies or an unsupported study type.
    pub fn add_design_study(&mut self, kind: StudyTypes) -> Result<&Study, SimError> {
        if self.registry.bodies.is_empty() {
            return Err(bad("the design has no simulation bodies"));
        }
        let mut view = Studies::model(0);
        let id = view.add(kind, "", self)?.id();
        let index = (0..view.count(self))
            .find(|&i| view.item(self, i).is_ok_and(|s| s.id() == id))
            .ok_or_else(|| bad("missing study"))?;
        view.activate(self, index)?;
        view.item(self, index)
    }

    /// Edit the active case with the registry that owns its selections.
    ///
    /// # Errors
    /// No active study, no active case, or a rejected operation.
    pub fn edit_active_case<R>(
        &mut self,
        edit: impl FnOnce(&mut crate::LoadCase, &EntityRegistry) -> Result<R, SimError>,
    ) -> Result<R, SimError> {
        let study = self
            .studies
            .iter_mut()
            .find(|s| !s.is_deleted() && s.is_active())
            .ok_or_else(|| bad("select a simulation study"))?;
        let cases = study.load_cases_mut();
        let active = cases.active_state().active_id();
        let case = cases
            .items_mut()
            .iter_mut()
            .find(|c| c.id() == active)
            .ok_or_else(|| bad("select a load case"))?;
        let result = edit(case, &self.registry)?;
        invalidate(study);
        Ok(result)
    }

    /// Refresh the active study's readiness diagnostics.
    ///
    /// # Errors
    /// No selected study.
    pub fn check_active(&mut self) -> Result<&[crate::study::PrecheckMessage], SimError> {
        let study = self
            .studies
            .iter_mut()
            .find(|s| !s.is_deleted() && s.is_active())
            .ok_or_else(|| bad("select a simulation study"))?;
        Ok(study.evaluate_precheck_messages(&self.registry))
    }
}

fn invalidate(s: &mut Study) {
    let previous = s.result_state();
    let kind = s.study_type();
    let runs = s.last_solve_time();
    s.state = crate::study::StudyState::new(kind);
    s.state.last_solve_time = runs;
    if previous != StudyResultStates::NoResultState {
        s.set_result_state(StudyResultStates::OutOfDateResultState);
    }
    *s.mesh_db_mut() = MeshDb::new();
}
