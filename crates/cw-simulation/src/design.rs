//! Local study attachment to solids owned by a design document.
use crate::{
    Simulations, Studies, Study,
    enums::{StudyResultStates, StudyTypes},
    error::{ErrorCode, SimError},
    materials::Material,
    reference::{BrepEntities, EntityRegistry, naming::Names},
    results::MeshDb,
};
use cw_brep::BRepBody;
use std::collections::BTreeSet;

/// A solid in setup coordinates and its identity across rebuilds.
#[derive(Debug)]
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

/// An occurrence and the native body whose entity order it preserves.
#[derive(Debug)]
pub struct DesignInstance<'a> {
    /// Geometry in setup coordinates.
    pub solid: DesignSolid,
    /// Source geometry before rigid placement, for stable study selections.
    pub source: Option<&'a BRepBody>,
    /// Positional body key used by a version 4 document, if unambiguous.
    pub legacy_key: Option<String>,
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
    /// Missing or repeated identity, or exhaustion of body or entity identifiers.
    pub fn attach_design(
        &mut self,
        solids: Vec<DesignSolid>,
    ) -> Result<Vec<BrepEntities>, SimError> {
        self.attach_instances(
            solids
                .into_iter()
                .map(|solid| DesignInstance {
                    solid,
                    source: None,
                    legacy_key: None,
                })
                .collect(),
        )
        .map(|(tables, _)| tables)
    }

    /// Attach occurrence geometry using the source body to identify selections.
    /// Also reports whether an existing study needs to be saved again.
    ///
    /// # Errors
    /// Invalid identity, incompatible source topology or exhausted identifiers.
    pub fn attach_instances(
        &mut self,
        solids: Vec<DesignInstance<'_>>,
    ) -> Result<(Vec<BrepEntities>, bool), SimError> {
        let mut keys = BTreeSet::new();
        for instance in &solids {
            let s = &instance.solid;
            if s.key.is_empty() || !keys.insert(&s.key) {
                return Err(bad("expected distinct solid identifiers"));
            }
        }
        let mut registry = EntityRegistry::new();
        registry.bindings = self.registry.bindings.clone();
        registry.names = self.registry.names.clone();
        registry.retired = self.registry.retired.clone();
        let mut next = self
            .registry
            .bodies
            .iter()
            .chain(&self.registry.deleted_bodies)
            .copied()
            .max();
        let mut tables = Vec::with_capacity(solids.len());
        let mut changed = false;
        let mut migrated = false;
        for DesignInstance {
            solid: s,
            source,
            legacy_key,
        } in solids
        {
            if !registry.bindings.contains_key(&s.key)
                && let Some(legacy) = legacy_key
                && let Some(&(id, rev)) = registry.bindings.get(&legacy)
                && !registry.names.contains_key(&id)
                && rev == s.revision
            {
                registry.bindings.remove(&legacy);
                registry.bindings.insert(s.key.clone(), (id, rev));
                migrated = true;
            }
            let binding = registry.bindings.get(&s.key).copied();
            let revised = binding.is_some_and(|(_, rev)| rev != s.revision);
            changed |= revised;
            let id = if let Some((id, _)) = binding {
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
            let old = registry.names.get(&id);
            let native = source.unwrap_or(&s.body);
            if source.is_some()
                && (native.faces().len() != s.body.faces().len()
                    || native.topology().parts().edges.len()
                        != s.body.topology().parts().edges.len()
                    || native.topology().parts().vertices.len()
                        != s.body.topology().parts().vertices.len())
            {
                return Err(bad("placement changed simulation topology"));
            }
            let geometry =
                cw_brep::geometry_revision(native).map_err(|_| bad("invalid simulation solid"))?;
            let mut names = Names::rebuild(native, geometry, old, revised)
                .ok_or_else(|| bad("no remaining simulation entity ids"))?;
            if let Some(prior) = registry.retired.remove(&(id, names.undo_key()))
                && prior.len() == names.entries.len()
            {
                for (entry, &saved) in names.entries.iter_mut().zip(prior.iter()) {
                    entry.id = saved;
                }
            }
            if let Some(old) = old
                && old.undo_key() != names.undo_key()
            {
                // Undo may skip intermediate revisions, including a resize
                // which preserved every ID before a later cut removed some.
                let ids = registry
                    .retired
                    .range((id, 0)..=(id, u64::MAX))
                    .next_back()
                    .map(|(_, ids)| ids)
                    .filter(|ids| ids.iter().copied().eq(old.entries.iter().map(|e| e.id)))
                    .cloned()
                    .unwrap_or_else(|| old.entries.iter().map(|e| e.id).collect());
                registry.retired.insert((id, old.undo_key()), ids);
            }
            changed |= old.is_some_and(|v| *v != names);
            registry.next_entity.insert(id, names.next);
            registry.names.insert(id, names);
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
                if let Some(masses) = s.point_masses_mut() {
                    for mass in masses.items_mut() {
                        mass.refresh(&self.registry);
                    }
                }
                if changed {
                    invalidate(s);
                }
            }
        }
        Ok((
            tables,
            (changed || migrated) && self.studies.iter().any(|s| !s.is_deleted()),
        ))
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
        self.create_design_study(|view, sim| Ok(view.add(kind, "", sim)?.id()))
    }

    /// Create and activate a transient heat-transfer study for the attached solids.
    ///
    /// # Errors
    /// No attached bodies or an invalid simulation model.
    pub fn add_design_thermal_transient(&mut self) -> Result<&Study, SimError> {
        self.create_design_study(|view, sim| Ok(view.add_thermal_transient("", sim)?.id()))
    }

    fn create_design_study(
        &mut self,
        create: impl FnOnce(&mut Studies, &mut Self) -> Result<u64, SimError>,
    ) -> Result<&Study, SimError> {
        if self.registry.bodies.is_empty() {
            return Err(bad("the design has no simulation bodies"));
        }
        let mut view = Studies::model(0);
        let id = create(&mut view, self)?;
        let index = (0..view.count(self))
            .find(|&i| view.item(self, i).is_ok_and(|s| s.id() == id))
            .ok_or_else(|| bad("missing study"))?;
        view.activate(self, index)?;
        view.item(self, index)
    }

    fn active_parts(&mut self) -> Result<(&mut Study, &EntityRegistry), SimError> {
        let s = self
            .studies
            .iter_mut()
            .find(|s| !s.is_deleted() && s.is_active())
            .ok_or_else(|| bad("select a simulation study"))?;
        Ok((s, &self.registry))
    }

    /// Apply the fields changed on a detached settings copy to a specific study.
    ///
    /// # Errors
    /// Deleted study, incompatible study type or a setup validation error.
    pub fn commit_setup(&mut self, id: u64, config: &crate::Settings) -> Result<(), SimError> {
        let (study, _) = self
            .study_context(id)
            .ok_or_else(|| bad("the study has been deleted"))?;
        study.commit_settings(config)?;
        invalidate(study);
        Ok(())
    }

    /// Apply mesh and transient settings together. Invalid schedules leave
    /// both the inputs and any existing results available.
    ///
    /// # Errors
    /// Missing study, incompatible setup, or an invalid thermal time schedule.
    pub fn commit_transient_setup(
        &mut self,
        id: u64,
        setup: &crate::Settings,
        time: &crate::transient::ThermalTransientGeneralSettings,
    ) -> Result<(), SimError> {
        let (study, _) = self
            .study_context(id)
            .ok_or_else(|| bad("the study has been deleted"))?;
        if !study.is_thermal_transient() {
            return Err(bad("select a transient thermal study"));
        }
        if let Some(field) = time.out_of_range().first() {
            return Err(bad(&format!("invalid transient setting {field}")));
        }
        study.commit_settings(setup)?;
        study.transient = Some(time.clone());
        invalidate(study);
        Ok(())
    }

    /// Commit an active study setup edit and clear data derived from the old inputs.
    ///
    /// # Errors
    /// Missing study or rejected edit. Rejected edits keep the previous setup.
    pub fn edit_active_setup<R>(
        &mut self,
        edit: impl FnOnce(
            &mut crate::Settings,
            &mut crate::MaterialAssignments,
            &EntityRegistry,
        ) -> Result<R, SimError>,
    ) -> Result<R, SimError> {
        let (study, registry) = self.active_parts()?;
        let mut settings = study.settings();
        let mut materials = study.material_assignments().clone();
        let result = edit(&mut settings, &mut materials, registry)?;
        study.commit_settings(&settings)?;
        *study.material_assignments_mut() = materials;
        invalidate(study);
        Ok(result)
    }

    /// Edit the active case with the registry that owns its selections.
    ///
    /// # Errors
    /// No active study, no active case, or a rejected operation.
    pub fn edit_active_case<R>(
        &mut self,
        edit: impl FnOnce(&mut crate::LoadCase, &EntityRegistry) -> Result<R, SimError>,
    ) -> Result<R, SimError> {
        let (study, _) = self.active_parts()?;
        let id = study.id();
        let active = study.load_cases().active_state().active_id();
        self.edit_case(id, active, edit)
    }

    /// Edit one named study and case without changing the active selection.
    ///
    /// # Errors
    /// A deleted owner or a rejected operation. Only successful changes invalidate results.
    pub fn edit_case<R>(
        &mut self,
        id: u64,
        case_id: u64,
        edit: impl FnOnce(&mut crate::LoadCase, &EntityRegistry) -> Result<R, SimError>,
    ) -> Result<R, SimError> {
        self.edit_case_with_status(id, case_id, edit)
            .map(|(result, _)| result)
    }

    /// Also report whether the case changed, so hosts can retain displayed
    /// results and the document's save point after an unchanged assignment.
    ///
    /// # Errors
    /// As for [`Self::edit_case`].
    pub fn edit_case_with_status<R>(
        &mut self,
        id: u64,
        case_id: u64,
        edit: impl FnOnce(&mut crate::LoadCase, &EntityRegistry) -> Result<R, SimError>,
    ) -> Result<(R, bool), SimError> {
        let (study, registry) = self
            .study_context(id)
            .ok_or_else(|| bad("select a study"))?;
        let case = study
            .load_cases_mut()
            .items_mut()
            .iter_mut()
            .find(|c| c.id() == case_id && c.is_valid())
            .ok_or_else(|| bad("select a load case"))?;
        let mut next = case.clone();
        let result = edit(&mut next, registry)?;
        let changed = *case != next;
        if changed {
            *case = next;
            invalidate(study);
        }
        Ok((result, changed))
    }

    /// Apply a validated study input change and discard the previous mesh and results.
    /// The callback must perform its checks before mutating the study.
    ///
    /// # Errors
    /// A deleted study or an input rejected by its native setter.
    pub fn edit_inputs<R>(
        &mut self,
        id: u64,
        change: impl FnOnce(&mut Study, &EntityRegistry) -> Result<R, SimError>,
    ) -> Result<R, SimError> {
        let (study, registry) = self
            .study_context(id)
            .ok_or_else(|| bad("select a study"))?;
        let result = change(study, registry)?;
        invalidate(study);
        Ok(result)
    }

    /// Refresh the active study's readiness diagnostics.
    ///
    /// # Errors
    /// No selected study.
    pub fn check_active(&mut self) -> Result<&[crate::study::PrecheckMessage], SimError> {
        let (study, registry) = self.active_parts()?;
        Ok(study.evaluate_precheck_messages(registry))
    }
}

fn invalidate(s: &mut Study) {
    let previous = s.result_state();
    let kind = s.setup_type();
    let runs = s.last_solve_time();
    s.state = crate::study::StudyState::new(kind);
    s.state.last_solve_time = runs;
    if previous != StudyResultStates::NoResultState {
        s.set_result_state(StudyResultStates::OutOfDateResultState);
    }
    *s.mesh_db_mut() = MeshDb::new();
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};

    fn block(name: &str, x: f64) -> DesignSolid {
        let bounds = OrientedBoundingBox3D::create(
            Point3::new(x, 0., 0.),
            Vector3::X,
            Vector3::Y,
            2.,
            1.,
            1.,
        )
        .unwrap();
        DesignSolid {
            key: name.into(),
            revision: x.to_bits(),
            body: TemporaryBRepManager::get().create_box(&bounds).unwrap(),
            material: Some(Material::new(
                "Steel".into(),
                "Metal".into(),
                0.00785,
                2.0e9,
                2.5e6,
                4.0e6,
            )),
        }
    }

    #[test]
    fn workspace_transient_settings_are_atomic_and_survive_reopen() {
        use crate::transient::OutputIntervalType;
        let mut sim = Simulations::new();
        assert!(sim.add_design_thermal_transient().is_err());
        sim.attach_design(vec![block("plate", 0.)]).unwrap();
        sim.add_design_study(StudyTypes::LinearStaticStressStudyType)
            .unwrap();
        let transient = sim.add_design_thermal_transient().unwrap();
        let id = transient.id();
        let settings = transient.settings();
        let mut thermal = transient.thermal_transient_settings().unwrap().clone();
        assert_eq!(sim.active_index(), Some(1));
        thermal.set_end_time(0.);
        assert!(sim.commit_transient_setup(id, &settings, &thermal).is_err());
        thermal.set_end_time(12.);
        thermal.set_initial_temperature(323.15);
        thermal.set_output_interval_type(OutputIntervalType::TotalNumber);
        thermal.set_output_count(3);
        thermal.set_heat_conductance(Some(3.));
        sim.commit_transient_setup(id, &settings, &thermal).unwrap();
        let bytes = crate::persist::save_product(&sim).unwrap();
        let restored = crate::persist::load_product(&bytes).unwrap();
        let study = restored.studies().item(&restored, 1).unwrap();
        assert!(study.is_thermal_transient());
        assert_eq!(study.thermal_transient_settings(), Some(&thermal));
        assert_eq!(thermal.output_times(), [4., 8., 12.]);
    }

    #[test]
    fn automatic_mass_uses_study_density_before_and_after_reopen() {
        let mut sim = Simulations::new();
        let blocks = || vec![block("plate", 0.), block("a", 2.), block("b", 6.)];
        let tables = sim.attach_design(blocks()).unwrap();
        let id = sim
            .add_design_study(StudyTypes::LinearStaticStressStudyType)
            .unwrap()
            .id();
        sim.edit_inputs(id, |s, reg| {
            let sources = vec![
                crate::EntityRef::body(tables[1].body),
                crate::EntityRef::body(tables[2].body),
            ];
            let input = s
                .point_masses()
                .unwrap()
                .create_automatic_point_mass_input(sources, vec![tables[0].faces[0]])
                .unwrap();
            s.add_point_mass(&input, reg)
        })
        .unwrap();
        let light = Material::new(
            "Light".into(),
            "Metal".into(),
            0.003925,
            2.0e9,
            2.5e6,
            4.0e6,
        );
        sim.edit_active_setup(|_, materials, _| {
            materials
                .items_mut()
                .iter_mut()
                .find(|a| a.body() == tables[1].body)
                .unwrap()
                .assign_material(Some(&light))
        })
        .unwrap();
        let check = |sim: &Simulations| {
            let m = &sim.study_by_id(id).unwrap().point_masses().unwrap().items()[0];
            assert!((m.mass().unwrap() - 0.02355).abs() < 1e-10);
            assert!((m.location().x - 14. / 3.).abs() < 1e-10);
        };
        check(&sim);
        let mut sim = crate::persist::load(&crate::persist::save(&sim)).unwrap();
        sim.attach_design(blocks()).unwrap();
        check(&sim);
        sim.edit_inputs(id, |s, _| {
            s.point_masses_mut().unwrap().items_mut()[0].set_mass(5.)
        })
        .unwrap();
        sim.edit_active_setup(|_, materials, _| {
            materials
                .items_mut()
                .iter_mut()
                .find(|a| a.body() == tables[1].body)
                .unwrap()
                .revert_to_model_material()
        })
        .unwrap();
        sim.edit_inputs(id, |s, _| {
            let m = &mut s.point_masses_mut().unwrap().items_mut()[0];
            assert!((m.location().x - 4.).abs() < 1e-10);
            assert_eq!(m.mass()?, 5.);
            m.set_is_mass_overridden(false)?;
            assert!((m.mass()? - 0.0314).abs() < 1e-10);
            Ok(())
        })
        .unwrap();
    }

    #[test]
    fn automatic_mass_tracks_placed_solids_and_restores_after_override() {
        let mut sim = Simulations::new();
        let tables = sim
            .attach_design(vec![block("base", 0.), block("a", 2.), block("b", 6.)])
            .unwrap();
        let id = sim
            .add_design_study(StudyTypes::LinearStaticStressStudyType)
            .unwrap()
            .id();
        let face = tables[0].faces[0];
        let sources = vec![
            crate::EntityRef::body(tables[1].body),
            crate::EntityRef::body(tables[2].body),
        ];
        sim.edit_inputs(id, |s, reg| {
            let mut request = s
                .point_masses()
                .unwrap()
                .create_automatic_point_mass_input(sources, vec![face])
                .unwrap();
            request.measure(reg);
            assert!((request.mass() - 0.0314).abs() < 1e-10);
            s.add_point_mass(&request, reg)?;
            let m = &mut s.point_masses_mut().unwrap().items_mut()[0];
            assert_eq!(m.attachments(), &[face]);
            assert!((m.location().x - 4.).abs() < 1e-10);
            m.set_mass(1.)?;
            Ok(())
        })
        .unwrap();
        let mut sim = crate::persist::load(&crate::persist::save(&sim)).unwrap();
        sim.attach_design(vec![block("base", 0.), block("a", 2.), block("b", 8.)])
            .unwrap();
        sim.edit_inputs(id, |s, _| {
            let m = &mut s.point_masses_mut().unwrap().items_mut()[0];
            assert!((m.location().x - 5.).abs() < 1e-10);
            assert_eq!(m.mass()?, 1.);
            m.set_is_mass_overridden(false)?;
            assert!((m.mass()? - 0.0314).abs() < 1e-10);
            Ok(())
        })
        .unwrap();
    }

    #[test]
    fn selection_follows_geometry_through_reordering_and_expires_on_replacement() {
        use crate::enums::HealthStatuses;
        use crate::reference::{EntityKind, EntityRef, resolve_health};

        let mut sim = Simulations::new();
        let initial = sim
            .attach_design(vec![block("plate", 0.)])
            .unwrap()
            .remove(0);
        let mut sim = crate::persist::load(&crate::persist::save(&sim)).unwrap();
        let mut changed = block("plate", 0.);
        changed.revision = 1;
        changed.body.topology_mut().parts_mut().shells[0]
            .faces
            .swap(0, 1);
        let reordered = sim.attach_design(vec![changed]).unwrap().remove(0);
        assert_eq!(reordered.faces[1], initial.faces[0]);
        assert_eq!(reordered.faces[0], initial.faces[1]);
        assert_eq!(reordered.edges, initial.edges);
        assert_eq!(reordered.vertices, initial.vertices);
        let moved = sim
            .attach_design(vec![block("plate", 3.)])
            .unwrap()
            .remove(0);
        assert_eq!(moved.faces, initial.faces);
        assert!(!sim.entities().contains(&EntityRef::entity(
            initial.body,
            initial.faces[0].entity,
            EntityKind::Edge
        )));

        let mut replacement = block("plate", 0.);
        replacement.body = TemporaryBRepManager::get()
            .create_sphere(Point3::new(0., 0., 0.), 1.)
            .unwrap();
        replacement.revision = 2;
        let sphere = sim.attach_design(vec![replacement]).unwrap().remove(0);
        assert_eq!(sphere.body, initial.body);
        assert_eq!(
            resolve_health(&initial.faces, sim.entities()),
            HealthStatuses::InvalidHealthStatus
        );
        assert_eq!(
            resolve_health(&initial.edges, sim.entities()),
            HealthStatuses::InvalidHealthStatus
        );
        assert_eq!(
            resolve_health(&initial.vertices, sim.entities()),
            HealthStatuses::InvalidHealthStatus
        );
        let mut sim = crate::persist::load(&crate::persist::save(&sim)).unwrap();
        let rebuilt = sim
            .attach_design(vec![block("plate", 0.)])
            .unwrap()
            .remove(0);
        assert_ne!(rebuilt.faces[0], initial.faces[0]);
        assert!(!sim.entities().contains(&sphere.faces[0]));
    }

    #[test]
    fn resize_drill_and_undo_preserve_the_sides_of_the_block() {
        let mut sim = Simulations::new();
        let first = sim
            .attach_design(vec![block("part", 0.)])
            .unwrap()
            .remove(0);
        let mgr = TemporaryBRepManager::get();
        let mut resized = block("part", 3.);
        // The new minimum x coincides with the old maximum x.
        let bounds = OrientedBoundingBox3D::create(
            Point3::new(3., 0., 0.),
            Vector3::X,
            Vector3::Y,
            4.,
            1.,
            1.,
        )
        .unwrap();
        resized.body = mgr.create_box(&bounds).unwrap();
        let bigger = sim.attach_design(vec![resized]).unwrap().remove(0);
        assert_eq!(bigger.faces, first.faces);
        assert_eq!(bigger.edges, first.edges);
        assert_eq!(bigger.vertices, first.vertices);

        let mut drilled = block("part", 0.);
        let tool = mgr
            .create_cylinder_or_cone(Point3::new(0., 0., -2.), 0.2, Point3::new(0., 0., 2.), 0.2)
            .unwrap();
        mgr.boolean_operation(Some(&mut drilled.body), Some(&tool), 0)
            .unwrap();
        drilled.revision = 123;
        sim.attach_design(vec![block("part", 0.)]).unwrap();
        let cut = sim.attach_design(vec![drilled]).unwrap().remove(0);
        assert_eq!(cut.faces.len(), 7);
        assert!(first.faces.iter().all(|f| cut.faces.contains(f)), "{cut:?}");

        let spare = sim
            .registry
            .add_entity(first.body, crate::reference::EntityKind::Face)
            .unwrap();
        let mut other = block("part", 0.);
        other.body = mgr.create_sphere(Point3::new(0., 0., 0.), 1.).unwrap();
        other.revision = 99;
        let sphere = sim.attach_design(vec![other]).unwrap().remove(0);
        assert_ne!(spare, sphere.faces[0]);
        let undone = sim
            .attach_design(vec![block("part", 0.)])
            .unwrap()
            .remove(0);
        assert_eq!(undone.faces, first.faces);
        assert_eq!(undone.edges, first.edges);
        assert_eq!(undone.vertices, first.vertices);
    }

    #[test]
    fn native_rotations_and_skipped_undo_keep_kernel_sides() {
        let mut sim = Simulations::new();
        let initial = sim
            .attach_design(vec![block("part", 0.)])
            .unwrap()
            .remove(0);
        for angle in [std::f64::consts::FRAC_PI_2, std::f64::consts::PI] {
            let mut rotated = block("part", 0.);
            let pose = cw_math::Matrix4::rotation_about_axis(angle, Vector3::Z);
            TemporaryBRepManager::get()
                .transform(Some(&mut rotated.body), Some(pose))
                .unwrap();
            rotated.revision = angle.to_bits();
            let current = sim.attach_design(vec![rotated]).unwrap().remove(0);
            assert_eq!(current.faces, initial.faces);
            assert_eq!(current.edges, initial.edges);
            assert_eq!(current.vertices, initial.vertices);
        }
        let mut changed = block("part", 0.);
        changed.body = TemporaryBRepManager::get()
            .create_sphere(Point3::new(0., 0., 0.), 1.)
            .unwrap();
        changed.revision = 3;
        sim.attach_design(vec![changed]).unwrap();
        let undo = sim
            .attach_design(vec![block("part", 0.)])
            .unwrap()
            .remove(0);
        assert_eq!(undo.faces, initial.faces);

        let mut first = None;
        for height in [4., 8.] {
            let mut cylinder = block("cylinder", 0.);
            cylinder.body = TemporaryBRepManager::get()
                .create_cylinder_or_cone(
                    Point3::new(0., 0., 0.),
                    1.,
                    Point3::new(0., 0., height),
                    1.,
                )
                .unwrap();
            cylinder.revision = height.to_bits();
            let table = sim.attach_design(vec![cylinder]).unwrap().remove(0);
            assert_eq!(
                first.get_or_insert_with(|| table.faces.clone()),
                &table.faces
            );
        }
    }

    #[test]
    fn occurrence_rotation_and_legacy_fallback_identity_follow_the_source() {
        let mut sim = Simulations::new();
        let before = sim
            .attach_design(vec![block("solid-0", 0.), block("solid-1", 3.)])
            .unwrap();
        sim.registry.names.clear();
        let first = block("key-a", 0.);
        let second = block("key-b", 3.);
        let (migrated, _) = sim
            .attach_instances(vec![
                DesignInstance {
                    solid: first,
                    source: None,
                    legacy_key: Some("solid-0".into()),
                },
                DesignInstance {
                    solid: second,
                    source: None,
                    legacy_key: Some("solid-1".into()),
                },
            ])
            .unwrap();
        assert_eq!(migrated[1].faces, before[1].faces);
        let mut sim = crate::persist::load(&crate::persist::save(&sim)).unwrap();
        let native = block("key-b", 3.);
        let mut second = block("key-b", 3.);
        let rotate = cw_math::Matrix4::rotation_about_axis(0.73, Vector3::new(1., 2., 3.));
        TemporaryBRepManager::get()
            .transform(Some(&mut second.body), Some(rotate))
            .unwrap();
        second.revision = 128;
        let (placed, _) = sim
            .attach_instances(vec![DesignInstance {
                solid: second,
                source: Some(&native.body),
                legacy_key: Some("solid-0".into()),
            }])
            .unwrap();
        assert_eq!(placed[0].faces, before[1].faces);
        assert_eq!(placed[0].edges, before[1].edges);
        assert_eq!(placed[0].vertices, before[1].vertices);
        assert!(!sim.registry.contains(&before[0].faces[0]));
    }

    #[test]
    fn selection_table_rejects_duplicate_or_out_of_range_ids() {
        let mut sim = Simulations::new();
        let body = sim.attach_design(vec![block("plate", 0.)]).unwrap()[0].body;
        let names = sim.registry.names.get_mut(&body).unwrap();
        names.entries[1].id = names.entries[0].id;
        assert!(crate::persist::load(&crate::persist::save(&sim)).is_err());
        let names = sim.registry.names.get_mut(&body).unwrap();
        names.entries[1].id = names.next;
        assert!(crate::persist::load(&crate::persist::save(&sim)).is_err());
    }

    #[test]
    fn legacy_sequential_ids_only_survive_a_matching_revision() {
        let mut sim = Simulations::new();
        let first = sim
            .attach_design(vec![block("part", 0.)])
            .unwrap()
            .remove(0);
        sim.registry.names.clear();
        let mut bytes = crate::persist::save(&sim);
        // v4 has no selection-table count following its single binding.
        bytes[5..9].copy_from_slice(&4u32.to_le_bytes());
        let end = 9 + 4 + 4 + 4 + 4 + 8 + 4 + 4 + "part".len() + 4 + 8;
        bytes.drain(end..end + 4);
        let mut same = crate::persist::load(&bytes).unwrap();
        let loaded = same.attach_design(vec![block("part", 0.)]).unwrap();
        assert_eq!(loaded[0].faces, first.faces);
        let mut changed = crate::persist::load(&bytes).unwrap();
        let moved = changed.attach_design(vec![block("part", 2.)]).unwrap();
        assert!(!changed.registry.contains(&first.faces[0]));
        assert!(moved[0].faces[0].entity > u64::from(u32::MAX));
    }

    #[test]
    fn body_order_deletion_and_undo_keep_the_original_selection() {
        let mut sim = Simulations::new();
        let initial = sim
            .attach_design(vec![block("one", 0.), block("two", 4.)])
            .unwrap();
        let face = initial[0].faces[0];
        let reloaded = crate::persist::save(&sim);
        let mut sim = crate::persist::load(&reloaded).unwrap();
        let reordered = sim
            .attach_design(vec![block("two", 4.), block("one", 0.)])
            .unwrap();
        assert_eq!(reordered[1].faces[0], face);
        let replacement = sim.attach_design(vec![block("three", 3.)]).unwrap();
        assert_ne!(replacement[0].body, face.body);
        assert!(!sim.entities().contains(&face));
        let restored = sim.attach_design(vec![block("one", 0.)]).unwrap();
        assert_eq!(restored[0].faces[0], face);
        assert!(sim.entities().contains(&face));
        assert!(
            sim.attach_design(vec![block("one", 0.), block("one", 3.)])
                .is_err()
        );
        assert!(sim.entities().contains(&face));
    }

    #[test]
    fn solve_attached_block_reload_the_setup_and_invalidate_when_moved() {
        let mut sim = Simulations::new();
        let tables = sim.attach_design(vec![block("bar", 0.)]).unwrap();
        sim.add_design_study(StudyTypes::LinearStaticStressStudyType)
            .unwrap();
        let faces = &tables[0].faces;
        sim.edit_active_case(|case, reg| {
            let cs = case.constraints_mut();
            let pin = cs.create_fixed_constraint_input(vec![faces[0]], None);
            cs.add(Some(&pin), reg)?;
            let loads = case.loads_mut();
            let pressure = loads
                .create_pressure_load_input(vec![faces[1]], -1000.)
                .unwrap();
            loads.add(Some(&pressure), reg)?;
            Ok(())
        })
        .unwrap();
        let mut reopened = crate::persist::load(&crate::persist::save(&sim)).unwrap();
        reopened.attach_design(vec![block("bar", 0.)]).unwrap();
        let mut view = reopened.studies();
        let idx = reopened.active_index().unwrap();
        let task = view.solve_locally(&mut reopened, idx).unwrap();
        assert!(task.is_succeeded(), "{}", task.errors());
        let study = view.item(&reopened, idx).unwrap();
        assert!(!study.mesh_db().fields().is_empty());
        let before = study.settings();
        let rejected = reopened.edit_active_setup(|settings, _, _| {
            settings
                .mesh_settings_mut()?
                .set_absolute_element_size(0.43)?;
            Err::<(), _>(bad("cancelled edit"))
        });
        assert!(rejected.is_err());
        let study = view.item(&reopened, idx).unwrap();
        assert_eq!(study.settings(), before);
        assert!(!study.mesh_db().fields().is_empty());
        let bytes = crate::persist::save_product(&reopened).unwrap();
        let mut copy = crate::persist::load_product(&bytes).unwrap();
        copy.attach_design(vec![block("bar", 0.)]).unwrap();
        let restored = view.item(&copy, idx).unwrap();
        assert_eq!(restored.mesh_db().fields(), study.mesh_db().fields());
        assert_eq!(crate::persist::save_product(&copy).unwrap(), bytes);
        assert!(crate::persist::load_product(&bytes[..bytes.len() - 1]).is_err());
        assert!(
            !restored
                .mesh_db()
                .clone()
                .read_mesh_fragment_blob(1)
                .unwrap()
                .is_empty()
        );
        reopened.attach_design(vec![block("bar", 3.)]).unwrap();
        let study = view.item(&reopened, idx).unwrap();
        assert_eq!(
            study.result_state(),
            StudyResultStates::OutOfDateResultState
        );
        assert!(study.mesh_db().fields().is_empty());
    }
}
