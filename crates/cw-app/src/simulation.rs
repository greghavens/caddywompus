//! The study product belongs to one open document. Geometry is evaluated
//! only when a simulation command needs it.
mod view;
use crate::{
    documents::OpenDocument,
    error::{AppError, AppResult},
};
use cw_addins::core_api::simulation::Product as StudyProduct;
use cw_design::Document;
use cw_simulation::{Simulations, persist, reference::BrepEntities};
use std::borrow::Cow;

#[derive(Default)]
pub(crate) struct Product {
    pub(crate) studies: StudyProduct,
    plot: Option<view::View>,
}

fn fail(err: impl std::fmt::Display) -> AppError {
    AppError::failed(err.to_string())
}

impl Product {
    #[cfg(test)]
    pub(crate) fn has_plot(&self) -> bool {
        self.plot.is_some()
    }
    pub(crate) fn returned_from_host(&mut self) {
        if std::mem::take(&mut self.studies.invalidate_plot) {
            self.plot = self.studies.displayed.and_then(|id| {
                let t = self.studies.state.as_deref()?.study_by_id(id)?;
                view::View::read(t, false, "").ok()
            });
            if self.plot.is_none() {
                self.studies.displayed = None;
            }
        }
    }
    fn refresh(&mut self, doc: &Document) -> AppResult<()> {
        if self
            .studies
            .refresh(doc, crate::materials::simulation_material)
            .map_err(fail)?
        {
            self.plot = None;
            self.studies.displayed = None;
        }
        Ok(())
    }
    pub(crate) fn data<'a>(&self, doc: &'a Document) -> AppResult<Option<Cow<'a, [u8]>>> {
        if !self.studies.edited {
            return Ok(doc.simulation_data().map(Cow::Borrowed));
        }
        let sim = self.studies.state.as_ref().expect("edited study");
        Ok(Some(Cow::Owned(persist::save_product(sim).map_err(fail)?)))
    }
    pub(crate) fn stage(&mut self, doc: &mut Document) -> AppResult<()> {
        if self.studies.state.is_some()
            && let Err(error) = self.refresh(doc)
        {
            use std::io::Write;
            let _ = writeln!(std::io::stderr(), "{error}");
            // Reattachment is transactional. Keep the last complete study
            // with its original geometry revisions, including pending edits.
            // Saving the CAD model can proceed, but a study command must
            // retry attachment before it can expose selections or results.
            self.studies.revision = None;
            self.studies.tables.clear();
            self.studies.displayed = None;
            self.plot = None;
        }
        if let Some(Cow::Owned(data)) = self.data(doc)? {
            doc.set_simulation_data(Some(data));
            self.studies.edited = false;
        }
        Ok(())
    }
}

impl OpenDocument {
    /// Evaluate the simulation product against the live design.
    ///
    /// # Errors
    /// Incompatible setup data or invalid solid geometry.
    pub fn simulations(&mut self) -> AppResult<&Simulations> {
        self.simulation.refresh(&self.doc)?;
        Ok(self.simulation.studies.state.as_deref().expect("loaded"))
    }

    /// Edit studies of the current solids, including their local results.
    ///
    /// # Errors
    /// The product cannot be resolved or the study rejects the edit.
    pub fn edit_simulations<R>(
        &mut self,
        edit: impl FnOnce(
            &mut Simulations,
            &[(usize, BrepEntities)],
        ) -> Result<R, cw_simulation::SimError>,
    ) -> AppResult<R> {
        self.simulation.refresh(&self.doc)?;
        let product = &mut self.simulation;
        let sims = product.studies.state.as_deref_mut().expect("loaded");
        let result = edit(sims, &product.studies.tables);
        product.studies.edited |= result.is_ok();
        product.plot = None;
        product.studies.displayed = None;
        result.map_err(fail)
    }

    pub(crate) fn simulation_data(&self) -> AppResult<Option<Cow<'_, [u8]>>> {
        self.simulation.data(&self.doc)
    }
}

use crate::shell::Shell;
use cw_math::Vector3;
use cw_simulation::transient::{
    CASE_NAME as TRANSIENT, OutputIntervalType, ThermalTransientGeneralSettings as TimeSettings,
};
use cw_simulation::{
    ErrorCode, LoadTypes, SimError, Studies, StudyTypes, loads::VectorDefinition,
    reference::EntityRef, results::FieldValues,
};
use eframe::egui;

pub(crate) const IDS: &[&str] = &[
    "SimCasePropertiesCmd",
    "SimOverrideMaterialCommand",
    "SimCreateSimCaseCommand",
    "SimCopyStudyCommand",
    "SimNewConstraintCmd",
    "SimGravityActivateCommand",
    "SimGravityDeactivateCommand",
    "SimGravityCommand",
    "SimLinearBodyLoadCommand",
    "SimAngularBodyLoadCommand",
    "SimLoadsCommand",
    "SimThermalLoadsCmd",
    "SimFEACSPreSolveCheckCmd",
    "SimFEACSMeshSolveCmd",
    "SimSolveCmd",
    "SimSolveDetailsCmd",
    "SimSolveLogCmd",
    "SimToggleMeshCmd",
    "FinishResultsCmd",
    "SimResultsCmd",
    "SimLSSResultsCmd",
    "SimModalResultsCmd",
    "SimThermalSteadyResultsCmd",
    "SimThermalStressResultsCmd",
    "SimBucklingResultsCmd",
];

const TYPES: [(StudyTypes, &str); 5] = [
    (StudyTypes::LinearStaticStressStudyType, "Static Stress"),
    (StudyTypes::ModalFrequenciesStudyType, "Modal Frequencies"),
    (StudyTypes::ThermalStudyType, "Thermal"),
    (StudyTypes::ThermalStressStudyType, "Thermal Stress"),
    (
        StudyTypes::StructuralBucklingStudyType,
        "Structural Buckling",
    ),
];

const SUPPORTS: [(&str, &str); 5] = [
    ("fixed", "Fixed"),
    ("pin", "Pin"),
    ("frictionless", "Frictionless"),
    ("displacement", "Prescribed displacement"),
    ("remote", "Remote"),
];
const STRUCTURAL_LOADS: [(&str, &str, &str); 6] = [
    ("force", "Force", "N"),
    ("pressure", "Pressure", "MPa"),
    ("moment", "Moment", "N·m"),
    ("bearing", "Bearing", "N"),
    ("remoteForce", "Remote force", "N"),
    ("remoteMoment", "Remote moment", "N·m"),
];

const HEAT_LOADS: [(&str, &str, &str); 6] = [
    ("temperature", "Temperature", "°C"),
    ("convection", "Convection", "W/(m²·K)"),
    ("power", "Internal heat", "W"),
    ("volume", "Internal heat per volume", "W/m³"),
    ("surface", "Surface heat", "W"),
    ("flux", "Heat flux", "W/m²"),
];

pub(crate) struct Setup {
    doc: crate::documents::DocId,
    command: &'static str,
    index: usize,
    values: [f64; 3],
    application_point: [f64; 3],
    angular_accel: [f64; 3],
    translations: [bool; 3],
    rotations: [bool; 3],
    loaded_index: Option<usize>,
    transient: Option<TimeSettings>,
    material: String,
}

fn bad(message: &str) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

fn active(sim: &Simulations) -> Result<usize, SimError> {
    sim.active_index()
        .ok_or_else(|| bad("select a simulation study"))
}

fn study_of(sim: &Simulations) -> Result<&cw_simulation::Study, SimError> {
    sim.studies().item(sim, active(sim)?)
}

fn entities(
    parts: &[(usize, BrepEntities)],
    picked: &[String],
) -> Result<Vec<EntityRef>, SimError> {
    let mut selected = vec![];
    for id in picked {
        if let Some(slot) = id
            .strip_prefix("body:")
            .and_then(|s| s.parse::<usize>().ok())
        {
            let mut matches = parts.iter().filter(|(i, _)| *i == slot);
            let (_, body) = matches
                .next()
                .ok_or_else(|| bad("missing simulation body"))?;
            if matches.next().is_some() {
                return Err(bad("select a single body instance"));
            }
            let entity = EntityRef::body(body.body);
            if !selected.contains(&entity) {
                selected.push(entity);
            }
            continue;
        }
        let mut fields = id.split(':');
        let Some(what @ ("face" | "edge" | "vertex")) = fields.next() else {
            continue;
        };
        let Some(slot) = fields.next().and_then(|v| v.parse::<usize>().ok()) else {
            continue;
        };
        let Some(n) = fields.next().and_then(|v| v.parse::<usize>().ok()) else {
            continue;
        };
        let mut instances = parts.iter().filter(|p| p.0 == slot);
        let (_, table) = instances
            .next()
            .ok_or_else(|| bad("select geometry of the current model"))?;
        if instances.next().is_some() {
            return Err(bad("select an individual component instance"));
        }
        let refs = match what {
            "face" => &table.faces,
            "edge" => &table.edges,
            _ => &table.vertices,
        };
        let target = *refs
            .get(n)
            .ok_or_else(|| bad("the selected geometry is stale"))?;
        if !selected.contains(&target) {
            selected.push(target);
        }
    }
    if selected.is_empty() {
        return Err(bad("select geometry on a solid"));
    }
    Ok(selected)
}

fn flags([x, y, z]: [f64; 3]) -> Result<cw_simulation::AxisMaskDefinition, SimError> {
    if [x, y, z].iter().any(|&v| v != 0. && v != 1.) {
        return Err(bad("choose constrained axes"));
    }
    Ok(cw_simulation::AxisMaskDefinition::create(
        x != 0.,
        y != 0.,
        z != 0.,
    ))
}

fn support(
    cs: &cw_simulation::constraints::Constraints,
    picks: Vec<EntityRef>,
    kind: &str,
    args: &[f64],
) -> Result<cw_simulation::constraints::ConstraintInput, SimError> {
    let mm = |x: f64, y: f64, z: f64| Vector3::new(x * 0.1, y * 0.1, z * 0.1);
    Ok(match (kind, args) {
        ("" | "fixed", []) => cs.create_fixed_constraint_input(picks, None),
        ("pin", []) => cs.create_pin_constraint_input(picks, None),
        ("fixed", [x, y, z]) => cs.create_fixed_constraint_input(picks, Some(flags([*x, *y, *z])?)),
        ("pin", [x, y, z]) => cs.create_pin_constraint_input(picks, Some(flags([*x, *y, *z])?)),
        ("frictionless", []) => cs.create_frictionless_constraint_input(picks),
        ("displacement", [a, b, c, x, y, z]) => cs.create_prescribed_displacement_constraint_input(
            picks,
            Some(flags([*a, *b, *c])?),
            Some(mm(*x, *y, *z)),
        ),
        ("remote", [a, b, c, u, v, w, x, y, z]) => cs.create_remote_constraint_input(
            picks,
            Some(flags([*a, *b, *c])?),
            Some(flags([*u, *v, *w])?),
            Some(mm(*x, *y, *z)),
        ),
        _ => return Err(bad("invalid constraint type, axes or position")),
    })
}

// The solver uses kg, cm and s. Convert only at the desktop boundary.
// A remote load adds a point in millimetres to the same vector definition.
fn structural_load(
    loads: &cw_simulation::loads::Loads,
    refs: Vec<EntityRef>,
    kind: &str,
    args: &[f64],
) -> Result<Option<cw_simulation::loads::LoadInput>, SimError> {
    let scale = match kind {
        "moment" | "remoteMoment" => 1e4,
        "" | "force" | "remoteForce" | "bearing" => 100.,
        _ => return Err(bad("invalid structural load type")),
    };
    let (vector, point) = match (kind, args) {
        ("remoteForce" | "remoteMoment", [x, y, z, u, v, w]) => {
            ([*x, *y, *z], Some(Vector3::new(u * 0.1, v * 0.1, w * 0.1)))
        }
        ("remoteForce" | "remoteMoment", _) => return Err(bad("enter the remote position")),
        (_, [x, y, z]) => ([*x, *y, *z], None),
        _ => return Err(bad("enter three components")),
    };
    let [x, y, z] = vector;
    let direction =
        VectorDefinition::create_by_vector(Vector3::new(x * scale, y * scale, z * scale))
            .ok_or_else(|| bad("invalid load vector"))?;
    let mut input = match kind {
        "moment" | "remoteMoment" => loads.create_moment_load_input(refs, direction),
        "bearing" => loads.create_bearing_load_input(refs, direction),
        _ => loads.create_force_load_input(refs, direction),
    };
    if let (Some(load), Some(at)) = (&mut input, point) {
        load.set_remote_position(Some(at))?;
    }
    Ok(input)
}

fn angular(
    sim: &mut Simulations,
    targets: Vec<EntityRef>,
    omega: Vector3,
    alpha: Vector3,
    point: Vector3,
) -> Result<(), SimError> {
    use cw_simulation::{enums::AngularGlobalDirectionModes, reference::EntityKind};
    let (mut stock, mut references): (Vec<_>, Vec<_>) = targets
        .into_iter()
        .partition(|e| e.kind == EntityKind::Body);
    if references.len() != 1 {
        return Err(bad("select one location reference and the affected bodies"));
    }
    let reference = references.pop().expect("single location");
    if stock.is_empty() {
        stock.push(EntityRef::body(reference.body));
    }
    sim.edit_active_case(|case, reg| {
        let loads = case.loads_mut();
        let input = loads
            .create_angular_global_load_input(
                stock,
                AngularGlobalDirectionModes::VectorAngularGlobalDirectionMode,
                point,
                Some(reference),
                (alpha.length() > 0.).then_some(alpha),
                (omega.length() > 0.).then_some(omega),
            )
            .ok_or_else(|| bad("set angular velocity or acceleration"))?;
        loads.add(Some(&input), reg)?;
        Ok(())
    })
}

fn gravity(sim: &mut Simulations, enable: bool, accel: Option<Vector3>) -> Result<(), SimError> {
    sim.edit_active_case(|case, registry| {
        let loads = case.loads_mut();
        if let Some(g) = loads
            .items_mut()
            .iter_mut()
            .find(|v| v.kind() == LoadTypes::GravityLoadType)
        {
            if let Some(v) = accel {
                g.set_acceleration(v)?;
            }
            g.set_suppressed(!enable)?;
        } else if enable {
            let input =
                loads.create_gravity_load_input(accel.unwrap_or(Vector3::new(0., 0., -980.665)));
            loads.add(input.as_ref(), registry)?;
        }
        Ok(())
    })
}

fn report(study: &cw_simulation::Study) -> String {
    let mut parts = vec![study.name()];
    for field in study.mesh_db().fields() {
        let range = match &field.values {
            FieldValues::Scalar(values) => values.iter().copied().filter(|v| v.is_finite()).fold(
                None,
                |range: Option<(f64, f64)>, v| {
                    Some(range.map_or((v, v), |(lo, hi)| (lo.min(v), hi.max(v))))
                },
            ),
            FieldValues::Displacement(values) | FieldValues::Vector(values) => {
                let max = values
                    .iter()
                    .map(|v| v.x.hypot(v.y).hypot(v.z))
                    .reduce(f64::max);
                if let Some(v) = max {
                    parts.push(format!("{} max {v:.5e}", field.name));
                }
                continue;
            }
            FieldValues::Tensor2(_) => continue,
        };
        if let Some((lo, hi)) = range {
            parts.push(format!("{} {lo:.5e} … {hi:.5e}", field.name));
        }
    }
    parts.join(" · ")
}

fn show_study(doc: &mut OpenDocument, wire: bool, field: &str) -> AppResult<()> {
    let study = study_of(doc.simulations()?).map_err(fail)?;
    if !wire && study.mesh_db().fields().is_empty() {
        return Err(fail("solve the study to obtain results"));
    }
    let plot = view::View::read(study, wire, field)?;
    doc.simulation.studies.displayed = (!wire).then_some(study.id());
    doc.simulation.plot = Some(plot);
    Ok(())
}
impl Product {
    pub(crate) fn paint(
        &self,
        doc: &Document,
        painter: &egui::Painter,
        camera: &crate::camera::Camera,
        rect: crate::viewport::ViewRect,
        origin: egui::Pos2,
    ) -> bool {
        if let Some(plot) = &self.plot
            && self.studies.revision == Some(doc.design().state_revision())
        {
            plot.paint(painter, camera, rect, origin);
            return true;
        }
        false
    }
}

fn execute(
    doc: &mut OpenDocument,
    id: &str,
    arg: &str,
    time: Option<&TimeSettings>,
) -> AppResult<String> {
    let picked: Vec<_> = doc
        .selection
        .iter()
        .map(|s| s.entity.id().to_owned())
        .collect();
    let label = crate::labels::label(id);
    if matches!(id, "SimSolveLogCmd" | "SimSolveDetailsCmd") {
        let study = study_of(doc.simulations()?).map_err(fail)?;
        return Ok(study.solve_details().map_or_else(
            || study.name(),
            |log| {
                log.messages()
                    .iter()
                    .map(|m| m.message())
                    .collect::<Vec<_>>()
                    .join(" · ")
            },
        ));
    }
    if id == "FinishResultsCmd" {
        doc.simulation.plot = None;
        doc.simulation.studies.displayed = None;
        return Ok(label);
    }
    if id == "SimToggleMeshCmd" {
        if let Some(v) = doc.simulation.plot.as_mut() {
            v.wire = !v.wire;
            if !v.wire && v.colors.is_empty() {
                doc.simulation.plot = None;
            }
        } else {
            show_study(doc, true, "")?;
        }
        return Ok(label);
    }
    if id.ends_with("ResultsCmd") {
        let result = report(study_of(doc.simulations()?).map_err(fail)?);
        show_study(doc, false, arg)?;
        return Ok(result);
    }
    let (load_kind, arguments) = if matches!(
        id,
        "SimThermalLoadsCmd" | "SimLoadsCommand" | "SimNewConstraintCmd"
    ) {
        let trimmed = arg.trim();
        let (key, rest) = trimmed
            .split_once(char::is_whitespace)
            .unwrap_or((trimmed, ""));
        if !key.is_empty() && key.chars().all(char::is_alphabetic) {
            (key, rest)
        } else if id == "SimThermalLoadsCmd" {
            ("temperature", trimmed)
        } else {
            ("", trimmed)
        }
    } else {
        ("", arg)
    };
    let values = || {
        arguments
            .split_whitespace()
            .map(|v| {
                v.parse::<f64>()
                    .ok()
                    .filter(|n| n.is_finite())
                    .ok_or_else(|| bad("invalid load value"))
            })
            .collect::<Result<Vec<_>, _>>()
    };
    doc.edit_simulations(|sim, tables| {
        let mut studies = sim.studies();
        match id {
            "SimCreateSimCaseCommand" => {
                if arg.eq_ignore_ascii_case(TRANSIENT) {
                    return sim.add_design_thermal_transient().map(|s| s.name());
                }
                let kind = TYPES
                    .iter()
                    .find(|(_, name)| name.eq_ignore_ascii_case(arg))
                    .map(|&(k, _)| k)
                    .ok_or_else(|| bad("select a study type"))?;
                return sim.add_design_study(kind).map(|s| s.name());
            }
            "SimCasePropertiesCmd" => {
                use cw_simulation::ElementSizeDeterminationTypes as Mode;
                let index = active(sim)?;
                let (selection, setting) = arg
                    .split_once(' ')
                    .ok_or_else(|| bad("choose the study and element size"))?;
                let target = selection
                    .parse::<usize>()
                    .map_err(|_| bad("invalid study"))?;
                let study = studies.item(sim, target)?;
                let target_id = study.id();
                let old_time = study.thermal_transient_settings().cloned();
                let settings = study.settings();
                let mut next = settings.clone();
                let m = next.mesh_settings_mut()?;
                let (mode, size) = setting
                    .split_once(' ')
                    .ok_or_else(|| bad("invalid mesh sizing mode"))?;
                let number = size
                    .parse::<f64>()
                    .ok()
                    .filter(|x| x.is_finite())
                    .ok_or_else(|| bad("invalid element size"))?;
                match mode {
                    "mm" => {
                        m.set_element_size_determination_type(
                            Mode::AbsoluteElementSizeDeterminationType,
                        )?;
                        m.set_absolute_element_size(number * 0.1)?;
                    }
                    "%" => {
                        m.set_element_size_determination_type(
                            Mode::SizeByModelElementSizeDeterminationType,
                        )?;
                        m.set_model_based_element_size(number * 0.01)?;
                    }
                    _ => return Err(bad("invalid mesh size unit")),
                }
                let mesh = settings.mesh_settings()?;
                let v = next.mesh_settings()?;
                let changed = mesh.element_size_determination_type()
                    != v.element_size_determination_type()
                    || mesh.model_based_element_size() != v.model_based_element_size()
                    || mesh.absolute_element_size() != v.absolute_element_size();
                studies.activate(sim, target)?;
                let result = if let Some(schedule) =
                    time.filter(|&t| Some(t) != old_time.as_ref() || changed)
                {
                    sim.commit_transient_setup(target_id, &next, schedule)
                } else if changed {
                    sim.commit_setup(target_id, &next)
                } else {
                    Ok(())
                };
                if let Err(err) = result {
                    studies.activate(sim, index)?;
                    return Err(err);
                }
            }
            "SimOverrideMaterialCommand" => {
                let targets = picked
                    .iter()
                    .filter_map(|s| crate::select_tools::body_of(s))
                    .collect::<std::collections::BTreeSet<_>>();
                if targets.is_empty() {
                    return Err(bad("select one or more study bodies"));
                }
                let chosen = if arg == "model" {
                    None
                } else {
                    Some(
                        crate::materials::simulation_material(arg)
                            .ok_or_else(|| bad("choose a valid simulation material"))?,
                    )
                };
                sim.edit_active_setup(|_, assignments, reg| {
                    assignments.sync(reg);
                    for n in targets {
                        let mut slots = tables.iter().filter(|(index, _)| *index == n);
                        let body = slots
                            .next()
                            .ok_or_else(|| bad("the selected body is no longer present"))?
                            .1
                            .body;
                        if slots.next().is_some() {
                            return Err(bad("select one occurrence of the component"));
                        }
                        let slot = assignments
                            .items_mut()
                            .iter_mut()
                            .find(|a| a.is_valid() && a.body() == body)
                            .ok_or_else(|| bad("no material assignment for this body"))?;
                        if let Some(m) = chosen.as_ref() {
                            slot.assign_material(Some(m))?;
                        } else {
                            slot.revert_to_model_material()?;
                        }
                    }
                    Ok(())
                })?;
            }
            "SimCopyStudyCommand" => {
                let index = active(sim)?;
                let copy = Studies::clone(&mut studies, sim, index)?.id();
                let index = (0..studies.count(sim))
                    .find(|&i| studies.item(sim, i).is_ok_and(|s| s.id() == copy))
                    .ok_or_else(|| bad("missing study copy"))?;
                studies.activate(sim, index)?;
                return Ok(studies.item(sim, index)?.name());
            }
            "SimNewConstraintCmd" => {
                let selected = entities(tables, &picked)?;
                sim.edit_active_case(|case, reg| {
                    let cs = case.constraints_mut();
                    let input = support(cs, selected, load_kind, &values()?)?;
                    cs.add(Some(&input), reg)?;
                    Ok(())
                })?;
            }
            "SimGravityActivateCommand" | "SimGravityDeactivateCommand" => {
                gravity(sim, id == "SimGravityActivateCommand", None)?
            }
            "SimAngularBodyLoadCommand" => {
                let args = values()?;
                let [x, y, z, a, b, c, u, v, w] = args.as_slice() else {
                    return Err(bad("enter velocity, acceleration and axis location"));
                };
                let targets = entities(tables, &picked)?;
                angular(
                    sim,
                    targets,
                    Vector3::new(*x, *y, *z),
                    Vector3::new(*a, *b, *c),
                    Vector3::new(u * 0.1, v * 0.1, w * 0.1),
                )?;
            }
            "SimGravityCommand"
            | "SimLinearBodyLoadCommand"
            | "SimLoadsCommand"
            | "SimThermalLoadsCmd" => {
                let nums = values()?;
                let vector = |scale: f64| {
                    let [x, y, z] = nums.as_slice() else {
                        return Err(bad("enter three components"));
                    };
                    Ok(Vector3::new(x * scale, y * scale, z * scale))
                };
                if id == "SimLinearBodyLoadCommand" {
                    let acceleration = vector(100.)?;
                    sim.edit_active_case(|case, reg| {
                        let loads = case.loads_mut();
                        if let Some(load) = loads
                            .items_mut()
                            .iter_mut()
                            .find(|l| l.is_valid() && l.kind() == LoadTypes::LinearGlobalLoadType)
                        {
                            load.set_acceleration(acceleration)?;
                            load.set_suppressed(false)?;
                        } else {
                            let input = loads.create_linear_global_load_input(acceleration);
                            loads.add(input.as_ref(), reg)?;
                        }
                        Ok(())
                    })?;
                } else if id == "SimGravityCommand" {
                    gravity(sim, true, Some(vector(100.)?))?;
                } else {
                    let refs = entities(tables, &picked)?;
                    sim.edit_active_case(|case, reg| {
                        let loads = case.loads_mut();
                        let input = match (id, load_kind, nums.as_slice()) {
                            ("SimThermalLoadsCmd", "convection", [coefficient, ambient]) => loads
                                .create_thermal_convection_load_input(
                                    refs,
                                    *coefficient,
                                    ambient + 273.15,
                                ),
                            // Internal power is kg cm²/s³. The area factors cancel
                            // for W/m², and W/m³ needs an extra factor of 0.01.
                            ("SimThermalLoadsCmd", "power", [watts]) => loads
                                .create_thermal_internal_heat_load_input(refs, watts * 1e4, false),
                            ("SimThermalLoadsCmd", "volume", [density]) => loads
                                .create_thermal_internal_heat_load_input(
                                    refs,
                                    density * 0.01,
                                    true,
                                ),
                            ("SimThermalLoadsCmd", "surface", [watts]) => loads
                                .create_thermal_surface_heat_load_input(refs, watts * 1e4, false),
                            ("SimThermalLoadsCmd", "flux", [flux]) => {
                                loads.create_thermal_surface_heat_load_input(refs, *flux, true)
                            }
                            ("SimThermalLoadsCmd", "temperature", [c]) => {
                                loads.create_applied_temperature_load_input(refs, c + 273.15)
                            }
                            ("SimLoadsCommand", "" | "pressure", [p]) => {
                                loads.create_pressure_load_input(refs, p * 1e4)
                            }
                            ("SimLoadsCommand", kind, numbers) => {
                                structural_load(loads, refs, kind, numbers)?
                            }
                            _ => None,
                        }
                        .ok_or_else(|| bad("invalid load or target geometry"))?;
                        loads.add(Some(&input), reg)?;
                        Ok(())
                    })?;
                }
            }
            "SimFEACSPreSolveCheckCmd" => {
                let notes = sim
                    .check_active()?
                    .iter()
                    .map(|m| m.message())
                    .collect::<Vec<_>>()
                    .join(" · ");
                return Ok(if notes.is_empty() {
                    format!("{label} · {:?}", study_of(sim)?.precheck_state())
                } else {
                    notes
                });
            }
            "SimFEACSMeshSolveCmd" | "SimSolveCmd" => {
                let idx = active(sim)?;
                let task = if id == "SimSolveCmd" {
                    studies.solve_locally(sim, idx)?
                } else {
                    studies
                        .generate_mesh(sim, idx)?
                        .ok_or_else(|| bad("mesh generation did not start"))?
                };
                if !task.is_succeeded() {
                    return Err(SimError::new(ErrorCode::OperationFailed, task.errors()));
                }
                if id == "SimSolveCmd" {
                    return Ok(report(study_of(sim)?));
                }
            }
            _ => return Err(bad("unknown simulation action")),
        }
        Ok(format!("{} · {label}", study_of(sim)?.name()))
    })
}

impl Setup {
    fn support_argument(&self) -> String {
        let encode =
            |[a, b, c]: [bool; 3]| format!("{} {} {}", u8::from(a), u8::from(b), u8::from(c));
        let kind = SUPPORTS[self.index].0;
        let axes = encode(self.translations);
        let [x, y, z] = self.values;
        match kind {
            "frictionless" => kind.to_owned(),
            "displacement" => format!("{kind} {axes} {x} {y} {z}"),
            "remote" => format!("{kind} {axes} {} {x} {y} {z}", encode(self.rotations)),
            _ => format!("{kind} {axes}"),
        }
    }
    fn support_valid(&self) -> bool {
        let kind = SUPPORTS[self.index].0;
        kind == "frictionless"
            || self.translations.contains(&true)
            || (kind == "remote" && self.rotations.contains(&true))
    }
}
fn support_setup(ui: &mut egui::Ui, input: &mut Setup) {
    egui::ComboBox::from_id_salt(input.command)
        .selected_text(SUPPORTS[input.index].1)
        .show_ui(ui, |ui| {
            for (i, (_, label)) in SUPPORTS.iter().enumerate() {
                ui.selectable_value(&mut input.index, i, *label);
            }
        });
    let kind = SUPPORTS[input.index].0;
    if kind == "frictionless" {
        return;
    }
    let labels = if kind == "pin" {
        ["Radial", "Axial", "Tangential"]
    } else {
        ["X", "Y", "Z"]
    };
    if kind == "remote" {
        ui.label("Translations");
    }
    ui.horizontal(|ui| {
        for (label, axis) in labels.into_iter().zip(&mut input.translations) {
            ui.checkbox(axis, label);
        }
    });
    if kind == "remote" {
        ui.label("Rotations");
        ui.horizontal(|ui| {
            for (label, axis) in ["X", "Y", "Z"].into_iter().zip(&mut input.rotations) {
                ui.checkbox(axis, label);
            }
        });
        ui.label("Remote point");
        vector_rows(ui, &mut input.values, "mm");
    } else if kind == "displacement" {
        for (i, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
            if input.translations[i] {
                component_row(ui, axis, &mut input.values[i], "mm");
            }
        }
    }
}
fn load_selector(
    ui: &mut egui::Ui,
    cmd: &str,
    index: &mut usize,
    choices: &[(&'static str, &'static str, &'static str)],
) -> (&'static str, &'static str) {
    egui::ComboBox::from_id_salt(cmd)
        .selected_text(choices[*index].1)
        .show_ui(ui, |ui| {
            for (i, (_, title, _)) in choices.iter().enumerate() {
                ui.selectable_value(index, i, *title);
            }
        });
    (choices[*index].0, choices[*index].2)
}
fn component_row(ui: &mut egui::Ui, label: &str, value: &mut f64, unit: &str) {
    ui.horizontal(|ui| {
        if !label.is_empty() {
            ui.label(label);
        }
        ui.add(
            egui::DragValue::new(value)
                .speed(0.1)
                .suffix(format!(" {unit}")),
        );
    });
}
fn vector_rows(ui: &mut egui::Ui, components: &mut [f64; 3], units: &str) {
    for (axis, component) in ["X", "Y", "Z"].into_iter().zip(components) {
        component_row(ui, axis, component, units);
    }
}
fn time_setup(ui: &mut egui::Ui, t: &mut TimeSettings) {
    let mut initial = t.initial_temperature() - 273.15;
    let mut end = t.end_time();
    let mut mode = t.output_interval_type();
    let mut interval = t.output_interval();
    let mut count = t.output_count();
    let mut custom = t.heat_conductance().is_some();
    let mut conductance = t.heat_conductance().unwrap_or(0.);
    egui::Grid::new("transient-thermal-setup").show(ui, |ui| {
        ui.label("Initial temperature");
        if ui
            .add(egui::DragValue::new(&mut initial).speed(0.1).suffix(" °C"))
            .changed()
        {
            t.set_initial_temperature(initial + 273.15);
        }
        ui.end_row();
        ui.label("End time");
        if ui
            .add(egui::DragValue::new(&mut end).speed(0.1).suffix(" s"))
            .changed()
        {
            t.set_end_time(end);
        }
        ui.end_row();
        ui.label("Outputs");
        ui.horizontal(|ui| {
            ui.radio_value(&mut mode, OutputIntervalType::ActualTime, "Interval");
            ui.radio_value(&mut mode, OutputIntervalType::TotalNumber, "Count");
        });
        t.set_output_interval_type(mode);
        ui.end_row();
        match mode {
            OutputIntervalType::ActualTime => {
                ui.label("Output interval");
                if ui
                    .add(egui::DragValue::new(&mut interval).speed(0.1).suffix(" s"))
                    .changed()
                {
                    t.set_output_interval(interval);
                }
            }
            OutputIntervalType::TotalNumber => {
                ui.label("Output count");
                if ui.add(egui::DragValue::new(&mut count)).changed() {
                    t.set_output_count(count);
                }
            }
        }
        ui.end_row();
        ui.checkbox(&mut custom, "Contact conductance");
        ui.add_enabled(
            custom,
            egui::DragValue::new(&mut conductance).suffix(" W/(m²·K)"),
        );
        t.set_heat_conductance(custom.then_some(conductance));
        ui.end_row();
    });
}

impl Shell {
    pub(crate) fn run_simulation(&mut self, id: &str, arg: &str) -> bool {
        self.apply_simulation(id, arg, None)
    }

    fn apply_simulation(&mut self, id: &str, arg: &str, time: Option<&TimeSettings>) -> bool {
        let Some(&command) = IDS.iter().find(|&&c| c == id) else {
            return false;
        };
        let Some(doc) = self.app.documents.active_mut() else {
            return true;
        };
        if arg.trim().is_empty()
            && matches!(
                id,
                "SimCreateSimCaseCommand"
                    | "SimNewConstraintCmd"
                    | "SimLoadsCommand"
                    | "SimThermalLoadsCmd"
                    | "SimGravityCommand"
                    | "SimAngularBodyLoadCommand"
                    | "SimLinearBodyLoadCommand"
                    | "SimOverrideMaterialCommand"
                    | "SimCasePropertiesCmd"
            )
        {
            self.study_input = Some(Setup {
                doc: doc.id(),
                command,
                material: "model".into(),
                loaded_index: None,
                application_point: [0.; 3],
                angular_accel: [0.; 3],
                translations: [true; 3],
                rotations: [true; 3],
                transient: None,
                index: if id == "SimCasePropertiesCmd" {
                    doc.simulations()
                        .ok()
                        .and_then(Simulations::active_index)
                        .unwrap_or(0)
                } else {
                    0
                },
                values: if command == "SimGravityCommand" {
                    [0., 0., -9.80665]
                } else {
                    [0.; 3]
                },
            });
            return true;
        }
        match execute(doc, id, arg, time) {
            Err(e) => self.status = format!("{}: {}", crate::labels::label(id), e.message()),
            Ok(msg) => {
                self.status = msg;
                if matches!(id, "SimSolveCmd" | "SimFEACSMeshSolveCmd")
                    && let Err(err) = show_study(doc, id != "SimSolveCmd", "")
                {
                    self.status = err.message().into();
                }
                if matches!(
                    id,
                    "SimOverrideMaterialCommand"
                        | "SimLoadsCommand"
                        | "SimNewConstraintCmd"
                        | "SimAngularBodyLoadCommand"
                        | "SimThermalLoadsCmd"
                ) {
                    doc.selection.clear();
                }
            }
        }
        true
    }

    pub(crate) fn study_window(&mut self, ctx: &egui::Context) {
        if self.study_input.is_none()
            && let Some(doc) = self.app.documents.active_mut()
            && let Some(id) = doc.simulation.studies.displayed
            && let Some(plot) = doc.simulation.plot.as_mut()
            && let Some(study) = doc
                .simulation
                .studies
                .state
                .as_deref()
                .and_then(|s| s.study_by_id(id))
            && let Err(err) = plot.result_window(ctx, study)
        {
            self.status = err.message().into();
        }
        let Some(input) = self.study_input.as_mut() else {
            return;
        };
        if self.app.documents.active_id() != Some(input.doc) {
            self.study_input = None;
            return;
        }
        let (mut apply, mut cancel, mut open) = (false, false, true);
        let cmd = input.command;
        let current = if cmd == "SimCasePropertiesCmd" {
            self.app
                .documents
                .active_mut()
                .and_then(|d| d.simulations().ok())
        } else {
            None
        };
        egui::Window::new(crate::labels::label(cmd))
            .open(&mut open)
            .resizable(false)
            .collapsible(false)
            .show(ctx, |ui| {
                if cmd == "SimOverrideMaterialCommand" {
                    egui::ComboBox::from_id_salt(cmd)
                        .selected_text(if input.material == "model" {
                            "Model material"
                        } else {
                            &input.material
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(
                                &mut input.material,
                                "model".into(),
                                "Model material",
                            );
                            for m in &crate::materials::libraries().materials {
                                ui.selectable_value(&mut input.material, m.name.clone(), &m.name);
                            }
                        });
                } else if cmd == "SimCasePropertiesCmd" {
                    if let Some(sim) = current {
                        let view = sim.studies();
                        for i in 0..view.count(sim) {
                            if let Ok(s) = view.item(sim, i) {
                                ui.radio_value(&mut input.index, i, s.name());
                            }
                        }
                        if let Ok(s) = view.item(sim, input.index) {
                            let setup = s.settings();
                            if let Ok(mesh) = setup.mesh_settings() {
                                use cw_simulation::ElementSizeDeterminationTypes as Mode;
                                if input.loaded_index != Some(input.index) {
                                    input.loaded_index = Some(input.index);
                                    input.transient = s.thermal_transient_settings().cloned();
                                    input.values = [
                                        mesh.absolute_element_size() * 10.,
                                        mesh.model_based_element_size() * 100.,
                                        0.,
                                    ];
                                    input.material = if mesh.element_size_determination_type()
                                        == Mode::AbsoluteElementSizeDeterminationType
                                    {
                                        "mm"
                                    } else {
                                        "%"
                                    }
                                    .to_owned();
                                }
                                ui.horizontal(|ui| {
                                    ui.radio_value(&mut input.material, "%".into(), "Model based");
                                    ui.radio_value(&mut input.material, "mm".into(), "Absolute");
                                });
                                let k = usize::from(input.material == "%");
                                ui.add(
                                    egui::DragValue::new(&mut input.values[k])
                                        .speed(0.1)
                                        .suffix(format!(" {}", input.material)),
                                );
                                if let Some(t) = &mut input.transient {
                                    time_setup(ui, t);
                                }
                            }
                        }
                    }
                } else if cmd == "SimCreateSimCaseCommand" {
                    for (k, (_, title)) in TYPES.iter().enumerate() {
                        ui.radio_value(&mut input.index, k, *title);
                    }
                    ui.radio_value(&mut input.index, TYPES.len(), TRANSIENT);
                } else if cmd == "SimAngularBodyLoadCommand" {
                    ui.label("Angular velocity");
                    vector_rows(ui, &mut input.values, "rad/s");
                    ui.label("Angular acceleration");
                    vector_rows(ui, &mut input.angular_accel, "rad/s²");
                    ui.label("Axis location");
                    vector_rows(ui, &mut input.application_point, "mm");
                } else if cmd == "SimNewConstraintCmd" {
                    support_setup(ui, input);
                } else if cmd == "SimThermalLoadsCmd" {
                    let (key, units) = load_selector(ui, cmd, &mut input.index, &HEAT_LOADS);
                    component_row(ui, "", &mut input.values[0], units);
                    if key == "convection" {
                        component_row(ui, "Ambient temperature", &mut input.values[1], "°C");
                    }
                } else if cmd == "SimLoadsCommand" {
                    let (kind, units) = load_selector(ui, cmd, &mut input.index, &STRUCTURAL_LOADS);
                    if kind == "pressure" {
                        component_row(ui, "", &mut input.values[0], units);
                    } else {
                        vector_rows(ui, &mut input.values, units);
                        if matches!(kind, "remoteForce" | "remoteMoment") {
                            ui.label("Application point");
                            vector_rows(ui, &mut input.application_point, "mm");
                        }
                    }
                } else {
                    vector_rows(ui, &mut input.values, "m/s²");
                }
                ui.horizontal(|ui| {
                    let valid = (cmd != "SimNewConstraintCmd" || input.support_valid())
                        && input
                            .transient
                            .as_ref()
                            .is_none_or(|t| t.out_of_range().is_empty());
                    apply = ui.add_enabled(valid, egui::Button::new("OK")).clicked();
                    if ui.button("Cancel").clicked() {
                        cancel = true;
                    }
                });
            });
        if apply {
            let [x, y, z] = input.values;
            let arg = match cmd {
                "SimOverrideMaterialCommand" => input.material.clone(),
                "SimCasePropertiesCmd" => format!(
                    "{} {} {}",
                    input.index,
                    input.material,
                    input.values[usize::from(input.material == "%")]
                ),
                "SimCreateSimCaseCommand" => {
                    TYPES.get(input.index).map_or(TRANSIENT, |t| t.1).to_owned()
                }
                "SimNewConstraintCmd" => input.support_argument(),
                "SimAngularBodyLoadCommand" => {
                    let [a, b, c] = input.angular_accel;
                    let [u, v, w] = input.application_point;
                    format!("{x} {y} {z} {a} {b} {c} {u} {v} {w}")
                }
                "SimThermalLoadsCmd" if input.index == 1 => format!("convection {x} {y}"),
                "SimThermalLoadsCmd" => format!("{} {x}", HEAT_LOADS[input.index].0),
                "SimLoadsCommand" => {
                    let kind = STRUCTURAL_LOADS[input.index].0;
                    match kind {
                        "pressure" => x.to_string(),
                        "remoteForce" | "remoteMoment" => {
                            let [u, v, w] = input.application_point;
                            format!("{kind} {x} {y} {z} {u} {v} {w}")
                        }
                        _ => format!("{kind} {x} {y} {z}"),
                    }
                }
                _ => format!("{x} {y} {z}"),
            };
            let time = input.transient.take();
            self.study_input = None;
            self.apply_simulation(cmd, &arg, time.as_ref());
        } else if cancel || !open {
            self.study_input = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::documents::Documents;
    use cw_design::{
        Design,
        geometry::{PrimitiveShape, SketchPlane},
    };
    use cw_simulation::StudyTypes;

    #[test]
    fn constraint_inputs_keep_pin_axes_and_transform_remote_and_driven_positions() {
        use cw_simulation::{
            AxisMaskDefinition,
            constraints::{Constraints, OwnerId},
        };
        let cs = Constraints::new(OwnerId(0), 0);
        let mask = AxisMaskDefinition::create(true, false, true);
        let pin = support(&cs, vec![], "pin", &[1., 0., 1.]).unwrap();
        assert_eq!(pin.translations(), Some(mask));
        let driven = support(&cs, vec![], "displacement", &[1., 0., 1., 10., -5., 30.]).unwrap();
        assert_eq!(driven.displacement(), Some(Vector3::new(1., -0.5, 3.)));
        let coupling = support(
            &cs,
            vec![],
            "remote",
            &[1., 0., 1., 0., 1., 0., 0., 20., -10.],
        )
        .unwrap();
        assert_eq!(coupling.translations(), Some(mask));
        assert_eq!(
            coupling.rotations(),
            Some(AxisMaskDefinition::create(false, true, false))
        );
        assert_eq!(coupling.remote_position(), Some(Vector3::new(0., 2., -1.)));
        assert!(support(&cs, vec![], "pin", &[1., 2., 3.]).is_err());
    }

    #[test]
    fn structural_targets_receive_converted_vectors_and_remote_points() {
        use cw_simulation::constraints::OwnerId;
        let loads = cw_simulation::loads::Loads::new(
            OwnerId(2),
            0,
            StudyTypes::LinearStaticStressStudyType,
        );
        let moment = structural_load(
            &loads,
            vec![],
            "remoteMoment",
            &[1., -2., 3., 10., 20., -30.],
        )
        .unwrap()
        .unwrap();
        assert_eq!(moment.remote_position(), Some(Vector3::new(1., 2., -3.)));
        assert_eq!(
            moment.vector_definition().unwrap().vector(),
            Some(Vector3::new(10000., -20000., 30000.))
        );
        let force = structural_load(&loads, vec![], "force", &[1., -2., 3.])
            .unwrap()
            .unwrap();
        assert_eq!(
            force.vector_definition().unwrap().vector(),
            Some(Vector3::new(100., -200., 300.))
        );
        assert!(structural_load(&loads, vec![], "remoteForce", &[1., 0., 0.]).is_err());
        assert!(structural_load(&loads, vec![], "moment", &[1., 2.]).is_err());
        assert!(
            structural_load(&loads, vec![EntityRef::body(0)], "bearing", &[1., 0., 0.])
                .unwrap()
                .is_none()
        );
    }

    #[test]
    fn transient_study_heats_a_selected_body_and_reports_the_requested_times() {
        use crate::{
            app::Application,
            selection::{EntityRef, Selection},
            shell::Shell,
        };
        let mut shell = Shell::new(Application::start(None));
        let doc = shell.app.documents.active_mut().unwrap();
        doc.design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["2 cm", "1 cm", "1 cm"],
                3,
            )
            .unwrap();

        execute(doc, "SimCreateSimCaseCommand", TRANSIENT, None).unwrap();
        let mut time = TimeSettings::default();
        time.set_output_interval_type(OutputIntervalType::TotalNumber);
        time.set_output_count(2);
        time.set_end_time(4.);
        time.set_initial_temperature(300.);
        execute(doc, "SimCasePropertiesCmd", "0 mm 5", Some(&time)).unwrap();
        let doc = shell.app.documents.active_mut().unwrap();
        doc.selection.add(Selection::new(
            EntityRef::new("SolidBodies", crate::select_tools::body_id(0)),
            None,
        ));
        shell.run_command(
            "SimOverrideMaterialCommand",
            "Aluminum",
            &mut crate::shell::DesktopPrompter,
        );
        let mesh = shell.body_meshes();
        let pick = |min: bool| {
            let face = mesh
                .faces
                .iter()
                .filter_map(|f| f.plane.map(|(p, n)| (f.face, p, n)))
                .find(|(_, _, n)| if min { n.x < -0.99 } else { n.x > 0.99 })
                .unwrap();
            Selection::new(
                EntityRef::new("Faces", format!("face:0:{}", face.0)),
                Some([face.1.x, face.1.y, face.1.z]),
            )
        };

        let doc = shell.app.documents.active_mut().unwrap();
        doc.selection.clear();
        doc.selection.add(Selection::new(
            EntityRef::new("SolidBodies", crate::select_tools::body_id(0)),
            None,
        ));
        execute(doc, "SimThermalLoadsCmd", "power 1", None).unwrap();
        doc.selection.clear();
        doc.selection.add(pick(true));
        execute(doc, "SimThermalLoadsCmd", "convection 25 15", None).unwrap();
        doc.selection.clear();
        doc.selection.add(pick(false));
        execute(doc, "SimThermalLoadsCmd", "65", None).unwrap();
        doc.selection.clear();
        execute(doc, "SimSolveCmd", "", None).unwrap();
        let study = study_of(doc.simulations().unwrap()).unwrap();
        assert_eq!(study.thermal_transient_settings(), Some(&time));
        let db = study.mesh_db();
        let samples: Vec<_> = db
            .fields()
            .iter()
            .filter(|f| f.name.ends_with(": Temperature"))
            .collect();
        assert_eq!(samples.len(), 2);
        assert!(samples[0].name.contains("@ 2 s"));
        assert!(samples[1].name.contains("@ 4 s"));
        let field = samples[1].name.clone();
        let previous = samples[0].name.clone();
        let latest = view::View::read(study, false, "").unwrap();
        let explicit = view::View::read(study, false, &field).unwrap();
        let early = view::View::read(study, false, &previous).unwrap();
        assert_eq!(latest.colors, explicit.colors);
        assert_ne!(latest.colors, early.colors);
        show_study(doc, false, &field).unwrap();
        assert!(
            doc.simulation
                .plot
                .as_ref()
                .is_some_and(|p| !p.colors.is_empty())
        );
        time.set_output_count(0);
        assert!(execute(doc, "SimCasePropertiesCmd", "0 mm 3", Some(&time)).is_err());
        let kept = study_of(doc.simulations().unwrap()).unwrap();
        assert_eq!(
            kept.settings()
                .mesh_settings()
                .unwrap()
                .absolute_element_size(),
            0.5
        );
        assert_eq!(kept.mesh_db().fields().len(), 6);
    }

    #[test]
    fn global_accelerations_preserve_targets_and_convert_linear_units() {
        use crate::{
            app::Application,
            selection::{EntityRef, Selection},
            shell::Shell,
        };
        let mut shell = Shell::new(Application::start(None));
        let doc = shell.app.documents.active_mut().unwrap();
        doc.design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["2 cm", "1 cm", "1 cm"],
                3,
            )
            .unwrap();
        execute(doc, "SimCreateSimCaseCommand", TYPES[0].1, None).unwrap();
        execute(doc, "SimLinearBodyLoadCommand", "0 0 -2", None).unwrap();
        execute(doc, "SimLinearBodyLoadCommand", "0 0 -3", None).unwrap();
        let mesh = shell.body_meshes();
        let pick = |min: bool| {
            let face = mesh
                .faces
                .iter()
                .filter_map(|f| f.plane.map(|(p, n)| (f.face, p, n)))
                .find(|(_, _, n)| if min { n.x < -0.99 } else { n.x > 0.99 })
                .unwrap();
            Selection::new(
                EntityRef::new("Faces", format!("face:0:{}", face.0)),
                Some([face.1.x, face.1.y, face.1.z]),
            )
        };

        let doc = shell.app.documents.active_mut().unwrap();
        doc.selection.add(pick(true));
        assert!(execute(doc, "SimAngularBodyLoadCommand", "0 0 0 0 0 0 0 0 0", None).is_err());
        execute(
            doc,
            "SimAngularBodyLoadCommand",
            "0 0 35 0 -4 0 10 0 5",
            None,
        )
        .unwrap();
        let study = study_of(doc.simulations().unwrap()).unwrap();
        let case = study.load_cases().active_load_case().unwrap().unwrap();
        let live = case.loads().items();
        let linear: Vec<_> = live
            .iter()
            .filter(|l| l.kind() == LoadTypes::LinearGlobalLoadType)
            .collect();
        assert_eq!(linear.len(), 1);
        assert_eq!(linear[0].acceleration(), Some(Vector3::new(0., 0., -300.)));
        let spin = live
            .iter()
            .find(|l| l.kind() == LoadTypes::AngularGlobalLoadType)
            .unwrap();
        assert_eq!(spin.angular_acceleration(), Some(Vector3::new(0., -4., 0.)));
        assert_eq!(spin.angular_velocity(), Some(Vector3::new(0., 0., 35.)));
        assert_eq!(spin.axis_location(), Some(Vector3::new(1., 0., 0.5)));
        assert_eq!(spin.entities().len(), 1);
        assert_eq!(
            spin.entities()[0].kind,
            cw_simulation::reference::EntityKind::Body
        );
    }

    #[test]
    fn selected_faces_drive_local_meshing_and_a_pressure_solve() {
        use crate::{
            app::Application,
            selection::{EntityRef, Selection},
            shell::Shell,
        };
        let mut shell = Shell::new(Application::start(None));
        let doc = shell.app.documents.active_mut().unwrap();
        doc.design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["2 cm", "1 cm", "1 cm"],
                3,
            )
            .unwrap();
        let setup = "SimCreateSimCaseCommand";
        assert!(shell.is_available(setup));
        shell.run_command(setup, TYPES[0].1, &mut crate::shell::DesktopPrompter);
        assert!(
            shell
                .app
                .documents
                .active_mut()
                .unwrap()
                .simulations()
                .unwrap()
                .active_index()
                .is_some(),
            "{}",
            shell.status()
        );
        shell.run_command(
            "SimCasePropertiesCmd",
            "0 mm 5",
            &mut crate::shell::DesktopPrompter,
        );
        let state = shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .simulations()
            .unwrap();
        let config = study_of(state).unwrap().settings();
        assert_eq!(config.mesh_settings().unwrap().absolute_element_size(), 0.5);
        let doc = shell.app.documents.active_mut().unwrap();
        doc.selection.add(Selection::new(
            EntityRef::new("SolidBodies", crate::select_tools::body_id(0)),
            None,
        ));
        shell.run_command(
            "SimOverrideMaterialCommand",
            "Aluminum",
            &mut crate::shell::DesktopPrompter,
        );
        let state = shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .simulations()
            .unwrap();
        assert_eq!(
            study_of(state).unwrap().material_assignments().items()[0]
                .material()
                .unwrap()
                .name(),
            "Aluminum"
        );
        let mesh = shell.body_meshes();
        let pick = |min: bool| {
            let face = mesh
                .faces
                .iter()
                .filter_map(|f| f.plane.map(|(p, n)| (f.face, p, n)))
                .find(|(_, _, n)| if min { n.x < -0.99 } else { n.x > 0.99 })
                .unwrap();
            Selection::new(
                EntityRef::new("Faces", format!("face:0:{}", face.0)),
                Some([face.1.x, face.1.y, face.1.z]),
            )
        };
        shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .selection
            .add(pick(true));
        shell.run_command(
            "SimNewConstraintCmd",
            "",
            &mut crate::shell::DesktopPrompter,
        );
        let pending = shell.study_input.take().expect("support input");
        assert_eq!(pending.support_argument(), "fixed 1 1 1");
        shell.run_command(
            "SimNewConstraintCmd",
            &pending.support_argument(),
            &mut crate::shell::DesktopPrompter,
        );
        assert!(
            shell
                .app
                .documents
                .active()
                .unwrap()
                .selection
                .iter()
                .next()
                .is_none(),
            "{}",
            shell.status()
        );
        shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .selection
            .add(pick(false));
        shell.run_command("SimLoadsCommand", "0.1", &mut crate::shell::DesktopPrompter);
        assert!(
            shell
                .app
                .documents
                .active()
                .unwrap()
                .selection
                .iter()
                .next()
                .is_none(),
            "{}",
            shell.status()
        );
        for command in [
            "SimGravityActivateCommand",
            "SimGravityDeactivateCommand",
            "SimFEACSPreSolveCheckCmd",
            "SimFEACSMeshSolveCmd",
            "SimSolveCmd",
            "SimResultsCmd",
        ] {
            shell.run_command(command, "", &mut crate::shell::DesktopPrompter);
            let state = shell
                .app
                .documents
                .active_mut()
                .unwrap()
                .simulations()
                .unwrap();
            let study = study_of(state).unwrap();
            if command == "SimFEACSMeshSolveCmd" {
                assert!(
                    !study.mesh_db().mesh_fragments().is_empty(),
                    "{}",
                    shell.status()
                );
            }
            if command == "SimSolveCmd" {
                assert!(!study.mesh_db().fields().is_empty(), "{}", shell.status());
            }
        }
        let product = &shell.app.documents.active().unwrap().simulation;
        let view = product.plot.as_ref().unwrap();
        assert!(!view.colors.is_empty());
        assert!(view.colors.iter().any(|x| *x != view.colors[0]));
        let saved =
            crate::simulation::persist::save_product(product.studies.state.as_deref().unwrap())
                .unwrap();
        let opened = crate::simulation::persist::load_product(&saved).unwrap();
        let restored =
            super::view::View::read(study_of(&opened).unwrap(), false, "Displacement").unwrap();
        assert_eq!(restored.colors.len(), view.colors.len());
        shell.run_command("SimToggleMeshCmd", "", &mut crate::shell::DesktopPrompter);
        assert!(
            shell
                .app
                .documents
                .active()
                .unwrap()
                .simulation
                .plot
                .as_ref()
                .unwrap()
                .wire
        );
        shell.run_command("FinishResultsCmd", "", &mut crate::shell::DesktopPrompter);
        assert!(
            shell
                .app
                .documents
                .active()
                .unwrap()
                .simulation
                .plot
                .is_none()
        );
        shell.run_command("SimResultsCmd", "", &mut crate::shell::DesktopPrompter);
        assert!(
            shell.status().contains("Displacement"),
            "{}",
            shell.status()
        );
        shell.run_command(
            "SimCopyStudyCommand",
            "",
            &mut crate::shell::DesktopPrompter,
        );
        let s = shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .simulations()
            .unwrap();
        assert_eq!(s.active_index(), Some(1));
        assert!(study_of(s).unwrap().mesh_db().fields().is_empty());
    }
    #[test]
    fn recovery_appends_cam_and_study_edits_to_the_original_file() {
        use cw_cam::enums::OperationTypes;
        let temp = tempfile::tempdir().unwrap();
        let path = temp.path().join("part.c3d");
        let mut app = crate::app::Application::start(None);
        let doc = app.documents.active_mut().unwrap();
        let id = doc.id();
        doc.design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["2 cm", "1 cm", "1 cm"],
                3,
            )
            .unwrap();
        app.save_as(id, &path, "blank").unwrap();
        let doc = app.documents.active_mut().unwrap();
        let (cam, _) = doc.manufacturing().unwrap();
        let input = cam.create_setup_input(OperationTypes::MillingOperation);
        let setup = cam.add_setup(input).unwrap();
        doc.edit_simulations(|s, _| {
            s.add_design_study(StudyTypes::LinearStaticStressStudyType)?;
            Ok(())
        })
        .unwrap();
        let archive = cw_design::document::export_product_bytes(
            doc.design(),
            doc.manufacturing_data().unwrap().as_deref(),
            doc.simulation_data().unwrap().as_deref(),
        )
        .unwrap();
        let entry = crate::recovery::RecoveryEntry {
            file: temp.path().join("backup.f3d"),
            name: "part".into(),
            original: Some(path.clone()),
            saved: std::time::SystemTime::now(),
        };
        std::fs::write(&entry.file, archive).unwrap();
        drop(app);

        let mut reopened = crate::app::Application::start(None);
        let id = reopened.recover(&entry).unwrap();
        let doc = reopened.documents.get_mut(id).unwrap();
        assert_eq!(doc.path(), Some(path.as_path()));
        assert!(doc.is_modified());
        assert_eq!(doc.manufacturing().unwrap().0.setups(), [setup]);
        assert_eq!(doc.simulations().unwrap().active_index(), Some(0));
        reopened.documents.save(id, "recovered").unwrap();
        drop(reopened);

        let restored = Document::open(&path).unwrap();
        assert_eq!(restored.versions().unwrap().len(), 2);
        assert!(restored.manufacturing_data().is_some());
        assert!(restored.simulation_data().is_some());
        drop(restored);
        let original = Document::open_version(&path, 1).unwrap();
        assert!(original.manufacturing_data().is_none());
        assert!(original.simulation_data().is_none());
    }

    #[test]
    fn failed_study_attachment_preserves_the_last_setup_while_saving_design_edits() {
        for edited in [false, true] {
            let temp = tempfile::tempdir().unwrap();
            let path = temp.path().join("attachment.c3d");
            let mut docs = Documents::new();
            let mut design = Design::new_parametric();
            let add_box = |design: &mut Design| {
                design
                    .add_primitive(
                        PrimitiveShape::Box,
                        SketchPlane::XY,
                        &["2 cm", "1 cm", "1 cm"],
                        3,
                    )
                    .unwrap()
            };
            add_box(&mut design);
            let id = docs.add(design);
            let key = docs
                .active_mut()
                .unwrap()
                .edit_simulations(|s, _| {
                    let key = s
                        .add_design_study(StudyTypes::LinearStaticStressStudyType)?
                        .id();
                    // Reserve the final body ID in an otherwise valid saved
                    // setup. The next new solid cannot acquire a study ID.
                    let mut setup = persist::save(s);
                    let offset = 5 + 4 + 4 + 4; // header, live count, one live ID
                    assert_eq!(setup[offset..offset + 4], 0u32.to_le_bytes());
                    setup[offset..offset + 4].copy_from_slice(&1u32.to_le_bytes());
                    setup.splice(offset + 4..offset + 4, u32::MAX.to_le_bytes());
                    *s = persist::load(&setup)?;
                    Ok(key)
                })
                .unwrap();
            docs.save_as(id, &path, "initial").unwrap();
            let doc = docs.active_mut().unwrap();
            if edited {
                doc.edit_simulations(|s, _| {
                    s.study_context(key).unwrap().0.set_name("New study name")
                })
                .unwrap();
            }
            let expected = doc.simulation_data().unwrap().unwrap().into_owned();
            add_box(doc.design_mut());
            assert!(doc.simulations().is_err());
            docs.save(id, "added solid").unwrap();
            let doc = docs.active_mut().unwrap();
            assert!(doc.simulations().is_err());
            doc.design_mut().undo().unwrap();
            assert!(doc.simulations().unwrap().study_by_id(key).is_some());
            drop(docs);
            let mut session = Documents::new();
            session.open(&path).unwrap();
            let reopened = session.active_mut().unwrap();
            assert_eq!(reopened.design().solid_bodies().len(), 2);
            assert_eq!(
                reopened.simulation_data().unwrap().as_deref(),
                Some(expected.as_slice())
            );
            assert!(reopened.simulations().is_err());
            assert!(reopened.simulation.studies.revision.is_none());
            assert!(reopened.simulation.studies.tables.is_empty());
            drop(session);
            let prior = Document::open_version(&path, 1).unwrap();
            assert_eq!(prior.design().solid_bodies().len(), 1);
            assert_eq!(prior.simulation_data() != Some(expected.as_slice()), edited);
            let mut original = Product::default();
            original.refresh(&prior).unwrap();
            assert!(original.studies.state.unwrap().study_by_id(key).is_some());
        }
    }

    #[test]
    fn studies_follow_document_revisions_and_recovery_archives() {
        let temp = tempfile::tempdir().unwrap();
        let mut design = Design::new_parametric();
        design
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["2 cm", "1 cm", "1 cm"],
                3,
            )
            .unwrap();
        let mut docs = Documents::new();
        let id = docs.add(design);
        let path = temp.path().join("beam.c3d");
        docs.save_as(id, &path, "blank").unwrap();
        let doc = docs.active_mut().unwrap();
        assert!(doc.simulations().unwrap().active_index().is_none());
        assert!(!doc.is_modified());
        doc.edit_simulations(|s, parts| {
            assert_eq!(parts.len(), 1);
            assert_eq!(parts[0].1.faces.len(), 6);
            let m = s.entities().design_material(parts[0].1.body).unwrap();
            assert!((m.density() - 0.00785).abs() < 0.00001);
            assert!((m.youngs_modulus() - 2.1e9).abs() < 1e6);
            s.add_design_study(StudyTypes::LinearStaticStressStudyType)?;
            Ok(())
        })
        .unwrap();
        assert!(doc.is_modified());
        let data = doc.simulation_data().unwrap();
        let archive =
            cw_design::document::export_product_bytes(doc.design(), None, data.as_deref()).unwrap();
        let file = temp.path().join("recovery.f3d");
        std::fs::write(&file, archive).unwrap();
        docs.save(id, "study").unwrap();
        assert!(!docs.active().unwrap().is_modified());
        drop(docs);
        assert!(
            Document::open_version(&path, 1)
                .unwrap()
                .simulation_data()
                .is_none()
        );
        for stored in [
            Document::open(&path).unwrap(),
            Document::import_f3d(&file).unwrap(),
        ] {
            assert!(stored.simulation_data().is_some());
            let mut product = Product::default();
            product.refresh(&stored).unwrap();
            let s = product.studies.state.unwrap();
            assert_eq!(s.active_index(), Some(0));
            assert_eq!(s.studies().count(&s), 1);
        }
    }
}
