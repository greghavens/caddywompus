//! The in-process local solve: meshes the study's bodies and solves a linear
//! static stress study with the crate's own mesher ([`crate::tetmesh`]) and
//! finite-element solver ([`crate::fem`]), with no external executable.
//!
//! The study setup maps onto the finite-element case as follows. These are
//! this crate's own modelling choices; each is the usual small-strain
//! engineering treatment.
//!
//! * **Bodies.** Every live solid body of the study's model is meshed from
//!   its registered triangulation or CAD faces. Its material is the study override,
//!   else the body's design material. A body without geometry or a
//!   material fails the run.
//! * **Element size.** An absolute size is used as given. A model-based size
//!   uses the largest model extent, reduced for short CAD edges. A local
//!   mesh control on a body lowers that body's size to the control's size
//!   (a multiplier scales the global size). No body goes below the minimum
//!   element size, a fraction of the global size.
//! * **Targets.** A face resolves to the mesh boundary nodes tagged with it,
//!   weighted by area. An edge resolves to the boundary nodes within a third
//!   of an element of its polyline, a vertex to the nearest boundary node, a
//!   body to all of its nodes.
//! * **Supports.** Fixed holds its translation mask in global axes.
//!   Prescribed displacement sets the masked components. Frictionless holds
//!   each node's normal. A pin holds radial (X), axial (Y) and tangential (Z)
//!   motion about the face's axis. A remote support couples the targets
//!   rigidly to a point at the remote position and holds the masked
//!   translations and rotations of that point.
//! * **Loads.** Pressure acts against the outward normal. A hydrostatic
//!   pressure carries only a value, so it acts as a uniform pressure. A
//!   force acts along its direction: Normal is into the face, Vector is the
//!   vector, Reference is the reference's axis or normal, and Angles rotates
//!   the reference direction (or X) about X, then Y, then Z. A force is
//!   split by area, or equally over edge and vertex nodes. It applies once
//!   in total, or to each target when it is per entity. Moments, remote
//!   forces and remote moments act through a distributing coupling, which
//!   adds no stiffness. A bearing load is spread over the half of the face
//!   that faces it, weighted by the cosine. Gravity and linear accelerations
//!   act as ρ·a. An angular load adds the centrifugal and tangential inertia
//!   −ρ(ω×(ω×r) + α×r). A point mass adds m·a at its position through a
//!   distributing coupling.
//! * **Contacts.** The nodes of the secondary side are tied to the closest
//!   point on the primary side within the activation distance (else the
//!   contact detection tolerance, else half an element). Bonded and offset
//!   bonded ties hold all components and sliding holds the normal only.
//!   Separation and rough contacts use an active set: a pair that opens is
//!   released, and a released pair that penetrates is re-tied. Separation
//!   ties the normal and rough ties all components.
//! * **Connectors.** A rigid connector couples its anchors and dependents
//!   rigidly to a point at the anchors' centroid, holding its fixed masks.
//!   An interpolation connector uses a distributing coupling. A bolt couples
//!   its head and its nut or thread location rigidly to their centroids and
//!   joins those points with a round beam of the bolt diameter (inferred
//!   from the head edge when 0) and material (custom, else steel). A preload
//!   is met exactly by superposing one unit pre-shortening solve per bolt.
//!   A torque preload is T / (K·d).
//! * **Rigid-body modes.** With the general setting on, every connected
//!   part of the model that has no support gets a statically determinate
//!   six-component support. The best-fit rigid motion is then removed from
//!   that part's displacement.
//!
//! The results go into the study's mesh database. The mesh becomes a mesh
//! fragment blob: an ASCII VTK XML unstructured grid of the tetrahedra.
//! Each solved load case adds the fields `<case>: Displacement` (per node),
//! `<case>: Stress` (per element), `<case>: Von Mises` (per node),
//! `<case>: Safety Factor` (per element) and `<case>: Reaction Force` (per
//! node).

// The three vector components read most clearly with explicit indices.
#![allow(clippy::needless_range_loop)]

use std::collections::{BTreeMap, BTreeSet};

use cw_math::Vector3;

use crate::connectors::Connector;
use crate::constraints::Constraint;
use crate::contacts::Contact;
use crate::document::Simulations;
use crate::enums::{
    AngularGlobalDirectionModes, BoltPreloadTypes, ConnectorTypes, ConstraintTypes, ContactTypes,
    ElementOrderTypes, ElementSizeDeterminationTypes, HealthStatuses, LoadTypes,
    LocalMeshSizeTypes, PointMassPositionTypes, PointMassTypes, RigidConnectorTypes,
    SafetyFactorTypes, SolveDetailsMessageSeverities, StudyTypes, VectorDefinitionTypes,
};
use crate::fem::{self, BeamSection, Elastic, StaticCase, TetMesh};
use crate::loadcase::LoadCase;
use crate::loads::{Load, VectorDefinition};
use crate::materials::Material;
use crate::reference::{BodyTessellation, EntityKind, EntityRef, EntityRegistry};
use crate::study::{SolveDetailsMessage, Study};
use crate::tetmesh::{self, BodyMesh};
use crate::{eigen, heat};

/// The steel a bolt gets when it has no custom material: E in kg/(cm·s²)
/// (200 GPa) and Poisson's ratio.
const BOLT_STEEL: (f64, f64) = (2.0e9, 0.3);

/// The most active-set passes a contact solve makes.
const MAX_CONTACT_PASSES: usize = 25;

/// The study types the in-process solver runs.
#[must_use]
pub const fn solves_in_process(study_type: StudyTypes) -> bool {
    matches!(
        study_type,
        StudyTypes::LinearStaticStressStudyType
            | StudyTypes::ModalFrequenciesStudyType
            | StudyTypes::ThermalStudyType
            | StudyTypes::ThermalStressStudyType
            | StudyTypes::StructuralBucklingStudyType
    )
}

/// The outcome of an in-process run: the solve-details messages, and
/// whether the run failed.
pub(crate) struct Outcome {
    pub(crate) messages: Vec<SolveDetailsMessage>,
    pub(crate) failed: bool,
}

fn log(text: String) -> SolveDetailsMessage {
    SolveDetailsMessage::new(
        SolveDetailsMessageSeverities::LogSolveDetailsMessageSeverity,
        text,
    )
}

fn error(text: String) -> SolveDetailsMessage {
    SolveDetailsMessage::new(
        SolveDetailsMessageSeverities::ErrorSolveDetailsMessageSeverity,
        text,
    )
}

fn warning(text: String) -> SolveDetailsMessage {
    SolveDetailsMessage::new(
        SolveDetailsMessageSeverities::WarningSolveDetailsMessageSeverity,
        text,
    )
}

/// Meshes (and, unless `mesh_only`, solves) the study at `pos` in process
/// and attaches the results to its mesh database.
pub(crate) fn run(sims: &mut Simulations, pos: usize, mesh_only: bool) -> Outcome {
    let mut messages = Vec::new();
    let result = run_inner(sims, pos, mesh_only, &mut messages);
    match result {
        Ok(()) => Outcome {
            messages,
            failed: false,
        },
        Err(text) => {
            messages.push(error(text));
            Outcome {
                messages,
                failed: true,
            }
        }
    }
}

fn run_inner(
    sims: &mut Simulations,
    pos: usize,
    mesh_only: bool,
    messages: &mut Vec<SolveDetailsMessage>,
) -> Result<(), String> {
    let model = build_model(sims.study_at(pos), sims.registry())?;
    messages.push(log(format!(
        "Mesh: {} nodes, {} elements, {} bodies",
        model.node_count,
        model.mesh.tets.len(),
        model.parts.len()
    )));
    if mesh_only {
        return attach(sims, pos, &model, None);
    }
    let study = sims.study_at(pos);
    let registry = sims.registry();
    let study_type = study.setup_type();
    if !solves_in_process(study_type) {
        return Err("the in-process solver does not run this study type".to_string());
    }
    let cases: Vec<&LoadCase> = study
        .load_cases()
        .items()
        .iter()
        .filter(|lc| lc.is_valid() && !lc.is_suppressed())
        .collect();
    if cases.is_empty() {
        return Err("the study has no load case to solve".to_string());
    }
    let mut fields = Vec::new();
    for lc in cases {
        let name = lc.name().to_string();
        let run = match study_type {
            StudyTypes::LinearStaticStressStudyType => {
                static_case(study, registry, &model, lc, messages)
            }
            StudyTypes::ThermalStudyType => match study.thermal_transient_settings() {
                Some(settings) => {
                    thermal_transient_case(study, registry, &model, lc, settings, messages)
                }
                None => thermal_only_case(study, registry, &model, lc, messages),
            },
            StudyTypes::ThermalStressStudyType => {
                thermal_stress_case(study, registry, &model, lc, messages)
            }
            StudyTypes::ModalFrequenciesStudyType => {
                modal_case(study, registry, &model, lc, messages)
            }
            StudyTypes::StructuralBucklingStudyType => {
                buckling_case(study, registry, &model, lc, messages)
            }
            _ => Err("the in-process solver does not run this study type".to_string()),
        };
        fields.extend(run.map_err(|e| format!("load case {name}: {e}"))?);
    }
    attach(sims, pos, &model, Some(fields))
}

/// The number of modes a modal or buckling study asks for: the mode-count
/// setting while its option is on, else 8.
fn mode_count(study: &Study) -> usize {
    let settings = study.settings();
    let adaptive = &settings.adaptive;
    if adaptive.mode_count_option_enabled {
        usize::try_from(adaptive.mode_count.max(1)).unwrap_or(8)
    } else {
        8
    }
}

fn static_case(
    study: &Study,
    registry: &EntityRegistry,
    model: &Model,
    lc: &LoadCase,
    messages: &mut Vec<SolveDetailsMessage>,
) -> Result<Vec<Field>, String> {
    let b = structural_builder(study, registry, model, lc, true)?;
    let (r, _, _) = solve_structural(study, &b, lc, Vec::new(), messages)?;
    messages.push(log(format!(
        "Load case {}: solved in {} iterations",
        lc.name(),
        r.iterations
    )));
    Ok(structural_fields(lc.name(), &r))
}

/// The steady thermal solution of load case `lc`.
fn solve_heat(
    study: &Study,
    registry: &EntityRegistry,
    model: &Model,
    lc: &LoadCase,
) -> Result<heat::ThermalResult, String> {
    let case = thermal_case(study, registry, model, lc)?;
    heat::solve_thermal(&model.mesh, &model.conductivity, &case).map_err(|e| e.to_string())
}

fn thermal_fields(case: &str, r: &heat::ThermalResult) -> Vec<Field> {
    vec![
        Field::Scalar(format!("{case}: Temperature"), r.temperature.clone()),
        Field::Vector(format!("{case}: Heat Flux"), r.flux.clone()),
        Field::Vector(format!("{case}: Thermal Gradient"), r.gradient.clone()),
    ]
}

fn thermal_only_case(
    study: &Study,
    registry: &EntityRegistry,
    model: &Model,
    lc: &LoadCase,
    messages: &mut Vec<SolveDetailsMessage>,
) -> Result<Vec<Field>, String> {
    let r = solve_heat(study, registry, model, lc)?;
    messages.push(log(format!(
        "Load case {}: thermal solve in {} iterations",
        lc.name(),
        r.iterations
    )));
    Ok(thermal_fields(lc.name(), &r))
}

/// The transient thermal solution of load case `lc`
/// ([`crate::transient`]): the temperatures, heat flux and gradient at each
/// output time, named `<case> @ <time> s: <quantity>`.
fn thermal_transient_case(
    study: &Study,
    registry: &EntityRegistry,
    model: &Model,
    lc: &LoadCase,
    settings: &crate::transient::ThermalTransientGeneralSettings,
    messages: &mut Vec<SolveDetailsMessage>,
) -> Result<Vec<Field>, String> {
    let times = settings.output_times();
    if times.is_empty() {
        return Err("the transient settings give no output time".to_string());
    }
    let case = thermal_case(study, registry, model, lc)?;
    let results = heat::solve_thermal_transient(
        &model.mesh,
        &model.conductivity,
        &model.capacity,
        &case,
        settings.initial_temperature(),
        &times,
    )
    .map_err(|e| e.to_string())?;
    let iterations: usize = results.iter().map(|r| r.iterations).sum();
    messages.push(log(format!(
        "Load case {}: transient thermal solve to {} s, {} outputs, {} iterations",
        lc.name(),
        settings.end_time(),
        times.len(),
        iterations
    )));
    let mut fields = Vec::new();
    for (r, time) in results.iter().zip(&times) {
        fields.extend(thermal_fields(&format!("{} @ {time} s", lc.name()), r));
    }
    Ok(fields)
}

fn thermal_stress_case(
    study: &Study,
    registry: &EntityRegistry,
    model: &Model,
    lc: &LoadCase,
    messages: &mut Vec<SolveDetailsMessage>,
) -> Result<Vec<Field>, String> {
    let t = solve_heat(study, registry, model, lc)?;
    // The thermal strain at each element node, interpolated through the
    // element like the temperature.
    let strain: Vec<Vec<[f64; 6]>> = (0..model.mesh.tets.len())
        .map(|e| {
            let alpha = model.expansion[model.mesh.material[e]];
            model
                .mesh
                .element_nodes(e)
                .iter()
                .map(|&n| {
                    let eps = alpha * (t.temperature[n] - REFERENCE_TEMPERATURE);
                    [eps, eps, eps, 0.0, 0.0, 0.0]
                })
                .collect()
        })
        .collect();
    let b = structural_builder(study, registry, model, lc, true)?;
    let (r, _, _) = solve_structural(study, &b, lc, strain, messages)?;
    messages.push(log(format!(
        "Load case {}: thermal solve in {} iterations, stress solve in {}",
        lc.name(),
        t.iterations,
        r.iterations
    )));
    let mut fields = thermal_fields(lc.name(), &t);
    fields.extend(structural_fields(lc.name(), &r));
    Ok(fields)
}

fn modal_case(
    study: &Study,
    registry: &EntityRegistry,
    model: &Model,
    lc: &LoadCase,
    messages: &mut Vec<SolveDetailsMessage>,
) -> Result<Vec<Field>, String> {
    let b = structural_builder(study, registry, model, lc, false)?;
    let (mesh, mut case) = b.finish();
    // A modal analysis is linear: every contact tie holds.
    for pair in &b.pairs {
        case.constraints.extend(pair.rows.iter().cloned());
    }
    let wanted = mode_count(study);
    // The modal study type does not support removing rigid-body modes
    // (§6.2), so a free body reports its six rigid modes near 0 Hz.
    let r =
        eigen::solve_modes(&mesh, &model.materials, &case, wanted).map_err(|e| e.to_string())?;
    let modes: Vec<(f64, &Vec<[f64; 3]>)> = r.frequencies.iter().copied().zip(&r.shapes).collect();
    let name = lc.name();
    let mut fields = Vec::new();
    for (k, (f, shape)) in modes.iter().enumerate() {
        messages.push(log(format!("Load case {name}: mode {} at {f} Hz", k + 1)));
        fields.push(Field::Displacement(
            format!("{name}: Mode {}", k + 1),
            shape[..model.node_count].to_vec(),
        ));
    }
    fields.push(Field::Scalar(
        format!("{name}: Frequencies"),
        modes.iter().map(|m| m.0).collect(),
    ));
    Ok(fields)
}

fn buckling_case(
    study: &Study,
    registry: &EntityRegistry,
    model: &Model,
    lc: &LoadCase,
    messages: &mut Vec<SolveDetailsMessage>,
) -> Result<Vec<Field>, String> {
    let b = structural_builder(study, registry, model, lc, true)?;
    let (r, mesh, case) = solve_structural(study, &b, lc, Vec::new(), messages)?;
    let buckling = eigen::solve_buckling(
        &mesh,
        &model.materials,
        &case,
        &r.point_stress,
        mode_count(study),
    )
    .map_err(|e| e.to_string())?;
    let name = lc.name();
    if buckling.load_factors.is_empty() {
        messages.push(warning(format!(
            "Load case {name}: the loads give no positive buckling load factor"
        )));
    }
    let mut fields = structural_fields(name, &r);
    for (k, (f, shape)) in buckling
        .load_factors
        .iter()
        .zip(&buckling.shapes)
        .enumerate()
    {
        messages.push(log(format!(
            "Load case {name}: buckling mode {} at load factor {f}",
            k + 1
        )));
        fields.push(Field::Displacement(
            format!("{name}: Buckling Mode {}", k + 1),
            shape[..model.node_count].to_vec(),
        ));
    }
    fields.push(Field::Scalar(
        format!("{name}: Load Factors"),
        buckling.load_factors.clone(),
    ));
    Ok(fields)
}

/// The stress-free temperature of a thermal stress solve, K (20 °C).
const REFERENCE_TEMPERATURE: f64 = 293.15;

/// The heat flow problem of load case `lc`: applied temperatures,
/// convection, radiation, internal and surface heat, and the contacts as
/// conductance links (perfect unless the contact gives a thermal
/// conductance per area).
fn thermal_case(
    study: &Study,
    registry: &EntityRegistry,
    model: &Model,
    lc: &LoadCase,
) -> Result<heat::ThermalCase, String> {
    let mut case = heat::ThermalCase::default();
    for l in live_loads(lc, registry) {
        let name = l.name();
        let need = |v: Option<f64>, what: &str| {
            v.ok_or_else(|| format!("load {name}: the {what} is not set"))
        };
        match l.kind() {
            LoadTypes::AppliedTemperatureLoadType => {
                let t = need(l.temperature, "temperature")?;
                for tg in targets_of(model, &l.entities)? {
                    case.fixed.insert(tg.node, t);
                }
            }
            LoadTypes::ThermalConvectionLoadType => {
                let h = need(l.convection_coefficient, "convection coefficient")?;
                let t = need(l.ambient_temperature, "ambient temperature")?;
                for tri in side_triangles(model, &l.entities)? {
                    case.convection.push((tri, h, t));
                }
            }
            LoadTypes::RadiationLoadType => {
                let e = need(l.emissivity, "emissivity")?;
                let t = need(l.ambient_temperature, "ambient temperature")?;
                for tri in side_triangles(model, &l.entities)? {
                    case.radiation.push((tri, e, t));
                }
            }
            LoadTypes::ThermalInternalHeatLoadType => {
                let q = need(l.heat_power, "heat power")?;
                let bodies: BTreeSet<u32> = l.entities.iter().map(|e| e.body).collect();
                let refs: Vec<EntityRef> = bodies.into_iter().map(EntityRef::body).collect();
                spread_heat(
                    &mut case,
                    &targets_of(model, &refs)?,
                    q,
                    l.is_per_unit_volume,
                );
            }
            LoadTypes::ThermalSurfaceHeatLoadType => {
                let q = need(l.heat_power, "heat power")?;
                spread_heat(
                    &mut case,
                    &targets_of(model, &l.entities)?,
                    q,
                    l.is_per_unit_area,
                );
            }
            _ => {}
        }
    }
    let tolerance = contact_tolerance(study, model);
    let k_max = model.conductivity.iter().fold(0.0_f64, |m, k| m.max(*k));
    let perfect = 1.0e3 * k_max * model.size;
    for contact in study.contacts().items() {
        if contact.deleted
            || contact.is_suppressed()
            || matches!(
                contact.kind,
                ContactTypes::FreeContactType | ContactTypes::UnknownContactType
            )
        {
            continue;
        }
        let primary = side_faces(model, &side_triangles(model, &contact.primary)?);
        let secondary = side_faces(model, &side_triangles(model, &contact.secondary)?);
        // Each secondary node's consistent share of the side's area.
        let mut area = BTreeMap::new();
        for face in &secondary {
            for p in fem::face_points(&model.mesh.nodes, &face.nodes) {
                for (&n, ni) in face.nodes.iter().zip(&p.n) {
                    *area.entry(n).or_insert(0.0) += p.w * ni;
                }
            }
        }
        let tol = contact.max_activation_distance.unwrap_or(tolerance);
        for (&s, &a) in &area {
            let Some(SidePoint {
                weights: master, ..
            }) = closest_point(&model.mesh.nodes, s, &primary, tol)
            else {
                continue;
            };
            // A contact without its own conductance takes a transient
            // study's general heat conductance, when set; otherwise the
            // sides join perfectly.
            let general = study
                .thermal_transient_settings()
                .and_then(crate::transient::ThermalTransientGeneralSettings::heat_conductance);
            let g = contact
                .thermal_conductance
                .or(general)
                .map_or(perfect, |c| c * a);
            let mut row = vec![(s, 1.0)];
            for &(m, w) in &master {
                row.push((m, -w));
            }
            case.links.push((row, g));
        }
    }
    Ok(case)
}

/// Spreads a heat input over targets: `q` per unit of target weight (area
/// or volume) when `per_unit`, else `q` in total split by weight.
fn spread_heat(case: &mut heat::ThermalCase, targets: &[Target], q: f64, per_unit: bool) {
    let total: f64 = targets.iter().map(|t| t.weight).sum();
    for t in targets {
        let share = if per_unit {
            q * t.weight
        } else if total > 0.0 {
            q * t.weight / total
        } else {
            q / targets.len() as f64
        };
        case.heat.push((t.node, share));
    }
}

/// A contact side's boundary face: its corner triangle and its nodes
/// (corners, then the edge nodes of a quadratic mesh).
struct SideFace {
    tri: [usize; 3],
    nodes: Vec<usize>,
}

/// The faces of the model-mesh corner triangles `tris`.
fn side_faces(model: &Model, tris: &[[usize; 3]]) -> Vec<SideFace> {
    let edges = model.mesh.edge_map();
    tris.iter()
        .map(|&tri| SideFace {
            tri,
            nodes: TetMesh::face_nodes(tri, &edges),
        })
        .collect()
}

/// A point on a contact side's face, found by [`closest_point`].
struct SidePoint {
    /// The face's index in the side's faces.
    face: usize,
    /// The point's barycentric coordinates on the face's corner triangle.
    bary: [f64; 3],
    /// The face's nodes with their interpolation weights at the point (the
    /// six-node face's shape functions on a quadratic mesh, else the
    /// barycentric weights).
    weights: Vec<(usize, f64)>,
}

/// The closest point to node `s` on the faces `faces` within `tol`, found on
/// their corner triangles. A face that has `s` among its nodes is skipped.
fn closest_point(nodes: &[[f64; 3]], s: usize, faces: &[SideFace], tol: f64) -> Option<SidePoint> {
    let p = nodes[s];
    let mut best: Option<(f64, usize, [f64; 3])> = None;
    for (i, face) in faces.iter().enumerate() {
        if face.nodes.contains(&s) {
            continue;
        }
        let [a, b, c] = face.tri.map(|n| nodes[n]);
        let q = tetmesh::closest_on_triangle(p, a, b, c);
        let d = dist2(p, q);
        if best.is_none_or(|(bd, _, _)| d < bd) {
            best = Some((d, i, q));
        }
    }
    let (d2, i, q) = best?;
    if d2.sqrt() > tol {
        return None;
    }
    let face = &faces[i];
    let [a, b, c] = face.tri.map(|n| nodes[n]);
    let l = barycentric(q, a, b, c);
    let w: Vec<f64> = if face.nodes.len() == 6 {
        crate::tet10::face_shape(l).to_vec()
    } else {
        l.to_vec()
    };
    Some(SidePoint {
        face: i,
        bary: l,
        weights: face.nodes.iter().copied().zip(w).collect(),
    })
}

/// The unit normal of face `face` at barycentric point `l`: the six-node
/// face's surface normal there, or the corner triangle's.
fn face_normal_at(nodes: &[[f64; 3]], face: &SideFace, l: [f64; 3]) -> Option<[f64; 3]> {
    if face.nodes.len() == 6 {
        let mut x = [[0.0; 3]; 6];
        for (k, &n) in face.nodes.iter().enumerate() {
            x[k] = nodes[n];
        }
        let (jac, normal) = crate::tet10::face_metric(&x, [l[1], l[2]]);
        (jac > 0.0).then_some(normal)
    } else {
        let [a, b, c] = face.tri.map(|n| nodes[n]);
        unit(cross(sub(b, a), sub(c, a)))
    }
}

// -- the model ---------------------------------------------------------------------------

/// One meshed body.
struct Part {
    body: u32,
    /// The global index of the part's first node.
    offset: usize,
    mesh: BodyMesh,
    tess: BodyTessellation,
    size: f64,
    /// The part's material index.
    material: usize,
}

/// The meshed bodies of a study.
struct Model {
    /// Measured once alongside the mesh and shared by the load cases.
    automatic_masses: BTreeMap<usize, (f64, [f64; 3])>,
    /// All bodies' elements in one mesh, with global node indices.
    mesh: TetMesh,
    /// The mesh nodes (the solve appends coupling nodes after them).
    node_count: usize,
    parts: Vec<Part>,
    materials: Vec<Elastic>,
    /// Each material's thermal conductivity.
    conductivity: Vec<f64>,
    /// Each material's thermal expansion coefficient.
    expansion: Vec<f64>,
    /// Each material's heat capacity per volume, density times specific
    /// heat.
    capacity: Vec<f64>,
    /// The global element size.
    size: f64,
}

impl Model {
    fn part(&self, body: u32) -> Option<&Part> {
        self.parts.iter().find(|p| p.body == body)
    }
}

/// The strength the safety factor of `body` divides by.
fn body_strength(study: &Study, material: &Material, body: u32) -> f64 {
    let kind = study
        .material_assignments()
        .items()
        .iter()
        .find(|a| a.body == body && !a.deleted)
        .map_or(SafetyFactorTypes::YieldStrengthSafetyFactorType, |a| {
            a.safety_factor_type
        });
    match kind {
        SafetyFactorTypes::YieldStrengthSafetyFactorType => material.yield_strength(),
        SafetyFactorTypes::UltimateTensileStrengthSafetyFactorType => {
            material.ultimate_tensile_strength()
        }
    }
}

fn build_model(study: &Study, registry: &EntityRegistry) -> Result<Model, String> {
    // An automatic point mass replaces its source solids. Only the selected
    // attachment geometry participates in the distributed coupling.
    let mut sources = BTreeSet::new();
    let mut automatic_masses = BTreeMap::new();
    if let Some(masses) = study.point_masses() {
        for (slot, pm) in masses.items().iter().enumerate() {
            if !pm.is_valid()
                || pm.is_suppressed()
                || pm.kind != PointMassTypes::AutomaticPointMassType
            {
                continue;
            }
            if !pm.attachments().iter().any(|e| registry.contains(e)) {
                return Err(format!(
                    "point mass {} has no remaining attachment",
                    pm.name
                ));
            }
            let (kg, at) = pm
                .solve_properties(registry, study.material_assignments())
                .ok_or_else(|| {
                    format!("cannot determine mass or center of gravity for {}", pm.name)
                })?;
            sources.extend(pm.bodies().iter().map(|b| b.body));
            automatic_masses.insert(slot, (kg, vec3(at)));
        }
    }
    let bodies: Vec<u32> = registry
        .bodies()
        .filter(|&b| {
            registry.model_of(b) == Some(study.model)
                && !registry.is_sheet_body(b)
                && !sources.contains(&b)
        })
        .collect();
    if bodies.is_empty() {
        return Err("the study has no bodies to mesh".to_string());
    }
    for &body in &bodies {
        if registry.tessellation(body).is_none() && registry.geometry(body).is_none() {
            return Err(format!("body {body} has no tessellation to mesh"));
        }
    }
    let settings = study.settings();
    let mesh_settings = &settings.mesh;
    let fraction = mesh_settings.model_based_element_size();
    let sizing = crate::meshsize::SizeSettings {
        fraction,
        fraction_in_shells: fraction,
        absolute: if mesh_settings.element_size_determination_type()
            == ElementSizeDeterminationTypes::AbsoluteElementSizeDeterminationType
        {
            mesh_settings.absolute_element_size()
        } else {
            0.
        },
        part_based: mesh_settings.is_scaling_mesh_size_per_part(),
        adjust_thin_solids: true,
        better_size_adjustment: true,
    };
    let cad = |id| {
        registry.geometry(id).map(|g| crate::meshsize::SizedBody {
            brep: g.brep.as_ref(),
            shell: false,
            local: 0.,
            local_is_multiplier: false,
        })
    };
    let size = if sizing.absolute > 0. {
        sizing.absolute
    } else if let Some(all) = bodies.iter().map(|&id| cad(id)).collect::<Option<Vec<_>>>() {
        crate::meshsize::average_size(&all, &sizing).map_err(|_| "cannot measure model edges")?
    } else {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut include = |v: [f64; 3]| {
            for k in 0..3 {
                lo[k] = lo[k].min(v[k]);
                hi[k] = hi[k].max(v[k]);
            }
        };
        for &body in &bodies {
            if let Some(t) = registry.tessellation(body) {
                for &v in &t.surface.vertices {
                    include(v);
                }
            } else if let Some(g) = registry.geometry(body) {
                let bb = g.brep.bounding_box();
                include(bb.min.as_array());
                include(bb.max.as_array());
            } else {
                return Err(format!("body {body} has no tessellation to mesh"));
            }
        }
        fraction * sub(hi, lo).into_iter().fold(0., f64::max)
    };
    if !size.is_finite() || size <= 0.0 {
        return Err("the element size is not usable".to_string());
    }
    let floor = mesh_settings.min_element_size() * size;
    let mut mesh = TetMesh::default();
    let mut parts = Vec::new();
    let mut materials = Vec::new();
    let mut conductivity = Vec::new();
    let mut expansion = Vec::new();
    let mut capacity = Vec::new();
    for &body in &bodies {
        let material = study
            .material_assignments()
            .effective(registry, body)
            .ok_or_else(|| format!("body {body} has no material"))?;
        if !material.is_valid_for_simulation() {
            return Err(format!(
                "the material of body {body} is not valid for simulation"
            ));
        }
        let mut body_size = if let Some(b) = cad(body) {
            crate::meshsize::body_size(&b, size, &sizing)
                .map_err(|_| format!("cannot measure edges of body {body}"))?
        } else {
            size
        };
        for control in study.local_mesh_controls().items() {
            if control.deleted
                || control.suppressed
                || !control.entities.iter().any(|e| e.body == body)
            {
                continue;
            }
            let local = match control.size_type {
                LocalMeshSizeTypes::MultiplierSizeType => size * control.mesh_size,
                _ => control.mesh_size,
            };
            if local.is_finite() && local > 0.0 {
                body_size = body_size.min(local);
            }
        }
        body_size = body_size.max(floor);
        let tess = if let Some(t) = registry.tessellation(body) {
            t.clone()
        } else {
            let geometry = registry
                .geometry(body)
                .ok_or_else(|| format!("body {body} has no tessellation to mesh"))?;
            crate::cadmesh::tessellate(
                geometry,
                &crate::edgemesh::EdgeMeshParams {
                    size: body_size,
                    max_turn_deg: mesh_settings.max_turn_angle().to_degrees(),
                    min_size_fraction: mesh_settings.min_element_size(),
                    even_segments: false,
                    retry_criteria: false,
                },
            )
            .map_err(|e| format!("body {body} surface: {e}"))?
        };
        let mut body_mesh = registry
            .geometry(body)
            .and_then(|geometry| {
                if registry.tessellation(body).is_some() {
                    return None;
                }
                tetmesh::mapped_block(
                    &geometry.brep,
                    &tess.surface,
                    body_size,
                    mesh_settings.max_aspect_ratio(),
                )
                .or_else(|| tetmesh::swept_mesh(&geometry.brep, &tess.surface, body_size))
                .or_else(|| tetmesh::radial_mesh(&tess.surface, body_size))
            })
            .unwrap_or_else(|| tetmesh::mesh_body(&tess.surface, body_size))
            .map_err(|e| format!("body {body} could not be meshed: {e}"))?;
        // A parabolic study meshes with ten-node elements: an edge node on
        // every edge, on the surface when the study creates curved elements.
        if mesh_settings.element_order_type() == ElementOrderTypes::ParabolicElementOrderType {
            let curved = mesh_settings.is_creating_curved_mesh_elements();
            body_mesh = if curved
                && registry.tessellation(body).is_none()
                && let Some(g) = registry.geometry(body)
            {
                body_mesh.quadratic_on_cad(&tess, g)
            } else {
                body_mesh.to_quadratic(&tess.surface, curved)
            };
        }
        let offset = mesh.nodes.len();
        let index = materials.len();
        conductivity.push(material.thermal_conductivity());
        expansion.push(material.thermal_expansion());
        capacity.push(material.density() * material.specific_heat());
        materials.push(Elastic {
            youngs_modulus: material.youngs_modulus(),
            poisson_ratio: material.poisson_ratio(),
            density: material.density(),
            yield_strength: body_strength(study, material, body),
        });
        mesh.nodes.extend_from_slice(&body_mesh.mesh.nodes);
        for tet in &body_mesh.mesh.tets {
            mesh.tets.push(tet.map(|n| n + offset));
            mesh.material.push(index);
        }
        for m in &body_mesh.mesh.mids {
            mesh.mids.push(m.map(|n| n + offset));
        }
        parts.push(Part {
            body,
            offset,
            mesh: body_mesh,
            tess,
            size: body_size,
            material: index,
        });
    }
    let node_count = mesh.nodes.len();
    Ok(Model {
        automatic_masses,
        mesh,
        node_count,
        parts,
        materials,
        conductivity,
        expansion,
        capacity,
        size,
    })
}

// -- targets -----------------------------------------------------------------------------

/// One target node: its global index, its weight (its consistent share of
/// the area for a face node or of the length for an edge node, 1 for a
/// vertex node, its lumped volume for a body node) and its consistent share
/// of the area-weighted outward normal (faces only).
#[derive(Debug, Clone, Copy)]
struct Target {
    node: usize,
    weight: f64,
    normal: [f64; 3],
}

/// The target nodes of `entity`.
fn entity_targets(model: &Model, entity: &EntityRef) -> Result<Vec<Target>, String> {
    let part = model
        .part(entity.body)
        .ok_or_else(|| format!("body {} is not part of the meshed model", entity.body))?;
    let nodes = &part.mesh.mesh.nodes;
    match entity.kind {
        EntityKind::Face => {
            let tag = part.tess.tag_of(entity.entity).ok_or_else(|| {
                format!(
                    "face {} of body {} is not in its tessellation",
                    entity.entity, entity.body
                )
            })?;
            // Each face node's consistent share of the area, ∫ Nᵢ dA, and of
            // the normal, ∫ Nᵢ n dA, over the face's three- or six-node
            // boundary faces.
            let edges = part.mesh.mesh.edge_map();
            let mut acc: BTreeMap<usize, Target> = BTreeMap::new();
            for (tri, f) in &part.mesh.boundary {
                if *f != tag {
                    continue;
                }
                let face = TetMesh::face_nodes(*tri, &edges);
                for p in fem::face_points(nodes, &face) {
                    for (&n, ni) in face.iter().zip(&p.n) {
                        let t = acc.entry(n).or_insert(Target {
                            node: n + part.offset,
                            weight: 0.0,
                            normal: [0.0; 3],
                        });
                        t.weight += p.w * ni;
                        for k in 0..3 {
                            t.normal[k] += p.w * ni * p.normal[k];
                        }
                    }
                }
            }
            if acc.is_empty() {
                return Err(format!(
                    "face {} of body {} has no mesh nodes",
                    entity.entity, entity.body
                ));
            }
            Ok(acc.into_values().collect())
        }
        EntityKind::Edge => {
            let line = part.tess.edges.get(&entity.entity).ok_or_else(|| {
                format!(
                    "edge {} of body {} has no polyline",
                    entity.entity, entity.body
                )
            })?;
            // The boundary nodes along the edge, each weighted by its
            // consistent share of the length of the mesh edges that lie
            // along it: half of a two-node edge to each end, or 1/6, 2/3 and
            // 1/6 of a three-node edge. A node along the edge on no such mesh
            // edge keeps a zero share.
            let tol = part.size / 3.0;
            let on_line: BTreeSet<usize> = boundary_nodes(part)
                .into_iter()
                .filter(|&n| distance_to_polyline(nodes[n], line) <= tol)
                .collect();
            let edges = part.mesh.mesh.edge_map();
            let mut shares: BTreeMap<usize, f64> = on_line.iter().map(|&n| (n, 0.0)).collect();
            let mut seen = BTreeSet::new();
            for (tri, _) in &part.mesh.boundary {
                for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                    let (a, c) = (tri[i].min(tri[j]), tri[i].max(tri[j]));
                    if !on_line.contains(&a) || !on_line.contains(&c) || !seen.insert((a, c)) {
                        continue;
                    }
                    let mid = edges.get(&(a, c)).copied();
                    if mid.is_some_and(|m| !on_line.contains(&m)) {
                        continue;
                    }
                    let length = match mid {
                        Some(m) => {
                            dist2(nodes[a], nodes[m]).sqrt() + dist2(nodes[m], nodes[c]).sqrt()
                        }
                        None => dist2(nodes[a], nodes[c]).sqrt(),
                    };
                    match mid {
                        Some(m) => {
                            *shares.entry(a).or_insert(0.0) += length / 6.0;
                            *shares.entry(c).or_insert(0.0) += length / 6.0;
                            *shares.entry(m).or_insert(0.0) += 2.0 * length / 3.0;
                        }
                        None => {
                            *shares.entry(a).or_insert(0.0) += length / 2.0;
                            *shares.entry(c).or_insert(0.0) += length / 2.0;
                        }
                    }
                }
            }
            let out: Vec<Target> = shares
                .into_iter()
                .map(|(n, w)| Target {
                    node: n + part.offset,
                    weight: w,
                    normal: [0.0; 3],
                })
                .collect();
            if out.is_empty() {
                return Err(format!(
                    "edge {} of body {} has no mesh nodes",
                    entity.entity, entity.body
                ));
            }
            Ok(out)
        }
        EntityKind::Vertex => {
            let p = part.tess.vertices.get(&entity.entity).ok_or_else(|| {
                format!(
                    "vertex {} of body {} has no point",
                    entity.entity, entity.body
                )
            })?;
            let n = boundary_nodes(part)
                .into_iter()
                .min_by(|&a, &b| dist2(nodes[a], *p).total_cmp(&dist2(nodes[b], *p)))
                .ok_or_else(|| format!("body {} has no boundary nodes", entity.body))?;
            Ok(vec![Target {
                node: n + part.offset,
                weight: 1.0,
                normal: [0.0; 3],
            }])
        }
        EntityKind::Body => {
            let mut weight = vec![0.0; nodes.len()];
            for e in 0..part.mesh.mesh.tets.len() {
                let el = fem::element(&part.mesh.mesh, e).map_err(|err| err.to_string())?;
                for (&n, w) in el.nodes.iter().zip(fem::lumped_weights(&el)) {
                    weight[n] += w;
                }
            }
            Ok(weight
                .into_iter()
                .enumerate()
                .map(|(n, w)| Target {
                    node: n + part.offset,
                    weight: w,
                    normal: [0.0; 3],
                })
                .collect())
        }
    }
}

/// The targets of several entities, merged per node.
fn targets_of(model: &Model, entities: &[EntityRef]) -> Result<Vec<Target>, String> {
    let mut acc: BTreeMap<usize, Target> = BTreeMap::new();
    for e in entities {
        for t in entity_targets(model, e)? {
            let slot = acc.entry(t.node).or_insert(Target {
                node: t.node,
                weight: 0.0,
                normal: [0.0; 3],
            });
            slot.weight += t.weight;
            for k in 0..3 {
                slot.normal[k] += t.normal[k];
            }
        }
    }
    Ok(acc.into_values().collect())
}

/// The nodes of the part's boundary faces, edge nodes included.
fn boundary_nodes(part: &Part) -> BTreeSet<usize> {
    part.mesh.boundary_nodes()
}

fn distance_to_polyline(p: [f64; 3], line: &[[f64; 3]]) -> f64 {
    if line.len() == 1 {
        return dist2(p, line[0]).sqrt();
    }
    line.windows(2)
        .map(|w| {
            let d = sub(w[1], w[0]);
            let l2 = dot(d, d);
            let t = if l2 > 0.0 {
                (dot(sub(p, w[0]), d) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            dist2(p, add(w[0], scale(d, t))).sqrt()
        })
        .fold(f64::INFINITY, f64::min)
}

/// The weighted centroid of targets.
fn centroid(model: &Model, targets: &[Target]) -> [f64; 3] {
    let total: f64 = targets.iter().map(|t| t.weight).sum();
    let mut c = [0.0; 3];
    for t in targets {
        let w = if total > 0.0 {
            t.weight / total
        } else {
            1.0 / targets.len() as f64
        };
        c = add(c, scale(model.mesh.nodes[t.node], w));
    }
    c
}

// -- the case under construction --------------------------------------------------------

/// A static case being built: the mesh grows by coupling nodes.
struct Builder<'a> {
    model: &'a Model,
    nodes: Vec<[f64; 3]>,
    case: StaticCase,
    /// The bolt preload pairs: (master A, master B, axial stiffness, target
    /// preload or `None`).
    bolts: Vec<Bolt>,
    /// The contact pairs that use an active set.
    pairs: Vec<ContactPair>,
    /// The nodes held by a support (for the rigid-body-mode pass).
    supported: BTreeSet<usize>,
    /// The rotation dofs of couplings, which get a small drilling stiffness.
    rotation_nodes: Vec<usize>,
}

struct Bolt {
    a: usize,
    b: usize,
    axis: [f64; 3],
    stiffness: f64,
    preload: Option<f64>,
}

/// One tie of a contact: the constraint rows, and the normal row whose sign
/// tells opening (positive) from penetration.
struct ContactPair {
    rows: Vec<Vec<(usize, f64)>>,
    /// The relative normal motion row (positive opening).
    normal: Vec<(usize, f64)>,
    /// The unit normal of the pair (the primary side's outward normal).
    direction: [f64; 3],
    unilateral: bool,
}

impl<'a> Builder<'a> {
    fn new(model: &'a Model) -> Self {
        Self {
            model,
            nodes: model.mesh.nodes.clone(),
            case: StaticCase::default(),
            bolts: Vec::new(),
            pairs: Vec::new(),
            supported: BTreeSet::new(),
            rotation_nodes: Vec::new(),
        }
    }

    fn add_node(&mut self, p: [f64; 3]) -> usize {
        self.nodes.push(p);
        self.nodes.len() - 1
    }

    fn force(&mut self, node: usize, f: [f64; 3]) {
        if f.iter().any(|c| *c != 0.0) {
            self.case.forces.push((node, f));
        }
    }

    /// Couples `targets` to a new master point at `center`: rigidly (the
    /// targets follow the master's rigid motion) or distributing (the master
    /// follows the targets' weighted mean motion). Returns the translation
    /// node and the rotation node of the master.
    fn couple(&mut self, targets: &[Target], center: [f64; 3], rigid: bool) -> (usize, usize) {
        let m = self.add_node(center);
        let r = self.add_node(center);
        self.rotation_nodes.push(r);
        if rigid {
            for t in targets {
                let d = sub(self.nodes[t.node], center);
                // u_s − U − θ × d = 0, per axis.
                let s = t.node;
                self.case.constraints.push(vec![
                    (3 * s, 1.0),
                    (3 * m, -1.0),
                    (3 * r + 1, -d[2]),
                    (3 * r + 2, d[1]),
                ]);
                self.case.constraints.push(vec![
                    (3 * s + 1, 1.0),
                    (3 * m + 1, -1.0),
                    (3 * r + 2, -d[0]),
                    (3 * r, d[2]),
                ]);
                self.case.constraints.push(vec![
                    (3 * s + 2, 1.0),
                    (3 * m + 2, -1.0),
                    (3 * r, -d[1]),
                    (3 * r + 1, d[0]),
                ]);
            }
        } else {
            let total: f64 = targets.iter().map(|t| t.weight.max(0.0)).sum();
            let w = |t: &Target| {
                if total > 0.0 {
                    t.weight.max(0.0) / total
                } else {
                    1.0 / targets.len() as f64
                }
            };
            // U − Σ w u_s = 0.
            for a in 0..3 {
                let mut row = vec![(3 * m + a, 1.0)];
                for t in targets {
                    row.push((3 * t.node + a, -w(t)));
                }
                self.case.constraints.push(row);
            }
            // J θ − Σ w d × (u_s − U) = 0, J = Σ w (|d|² I − d dᵀ).
            let mut j = [[0.0; 3]; 3];
            for t in targets {
                let d = sub(self.nodes[t.node], center);
                let wt = w(t);
                for p in 0..3 {
                    for q in 0..3 {
                        j[p][q] += wt * (if p == q { dot(d, d) } else { 0.0 } - d[p] * d[q]);
                    }
                }
            }
            for a in 0..3 {
                let mut row: Vec<(usize, f64)> = (0..3).map(|q| (3 * r + q, j[a][q])).collect();
                for t in targets {
                    let d = sub(self.nodes[t.node], center);
                    let wt = w(t);
                    // (d × v)_a = Σ_q ε_{a p q} d_p v_q.
                    for q in 0..3 {
                        let mut coef = 0.0;
                        for p in 0..3 {
                            coef += levi(a, p, q) * d[p];
                        }
                        if coef != 0.0 {
                            row.push((3 * t.node + q, -wt * coef));
                            row.push((3 * m + q, wt * coef));
                        }
                    }
                }
                self.case.constraints.push(row);
            }
        }
        (m, r)
    }

    /// The finished case: the drilling stiffness on coupling rotations and
    /// the mesh with the coupling nodes.
    fn finish(&self) -> (TetMesh, StaticCase) {
        let mut mesh = self.model.mesh.clone();
        mesh.nodes.clone_from(&self.nodes);
        let mut case = self.case.clone();
        // A coupling over collinear or coincident targets cannot hold the
        // rotation about their line; a drilling stiffness far below the
        // structure's keeps that rotation defined.
        let drill = drilling_stiffness(self.model);
        for &r in &self.rotation_nodes {
            for a in 0..3 {
                case.blocks.push((vec![3 * r + a], vec![vec![drill]]));
            }
        }
        (mesh, case)
    }
}

fn levi(i: usize, j: usize, k: usize) -> f64 {
    match (i, j, k) {
        (0, 1, 2) | (1, 2, 0) | (2, 0, 1) => 1.0,
        (0, 2, 1) | (2, 1, 0) | (1, 0, 2) => -1.0,
        _ => 0.0,
    }
}

/// The drilling stiffness of a coupling rotation: 1e-9 of E·h³.
fn drilling_stiffness(model: &Model) -> f64 {
    let e = model
        .materials
        .iter()
        .map(|m| m.youngs_modulus)
        .fold(0.0_f64, f64::max);
    1e-9 * e * model.size.powi(3)
}

// -- supports --------------------------------------------------------------------------

fn live_constraints<'a>(lc: &'a LoadCase, registry: &EntityRegistry) -> Vec<&'a Constraint> {
    lc.constraints()
        .items()
        .iter()
        .filter(|c| {
            c.is_valid()
                && !c.is_suppressed()
                && c.health_status(registry) == HealthStatuses::UpToDateHealthStatus
        })
        .collect()
}

fn apply_constraint(
    b: &mut Builder,
    c: &Constraint,
    registry: &EntityRegistry,
) -> Result<(), String> {
    let targets = targets_of(b.model, &c.entities)?;
    let mask = [
        c.constrained_translations.x,
        c.constrained_translations.y,
        c.constrained_translations.z,
    ];
    match c.kind {
        ConstraintTypes::FixedConstraintType => {
            for t in &targets {
                for a in 0..3 {
                    if mask[a] {
                        b.case.fixed.insert((t.node, a), 0.0);
                        b.supported.insert(t.node);
                    }
                }
            }
        }
        ConstraintTypes::PrescribedDisplacementConstraintType => {
            let d = vec3(c.displacement);
            for t in &targets {
                for a in 0..3 {
                    if mask[a] {
                        b.case.fixed.insert((t.node, a), d[a]);
                        b.supported.insert(t.node);
                    }
                }
            }
        }
        ConstraintTypes::FrictionlessConstraintType => {
            // Per face: a node shared by two supported faces holds both
            // normals.
            for e in &c.entities {
                for t in entity_targets(b.model, e)? {
                    let n = unit(t.normal).ok_or_else(|| {
                        format!(
                            "constraint {}: a frictionless support needs faces",
                            c.name()
                        )
                    })?;
                    b.case
                        .constraints
                        .push((0..3).map(|a| (3 * t.node + a, n[a])).collect());
                    b.supported.insert(t.node);
                }
            }
        }
        ConstraintTypes::PinConstraintType => {
            for e in &c.entities {
                let (p0, d) = registry
                    .axis_of(e)
                    .map(|(p, d)| (vec3(p), vec3(d)))
                    .ok_or_else(|| {
                        format!("constraint {}: a pin needs a cylindrical face", c.name())
                    })?;
                let d = unit(d)
                    .ok_or_else(|| format!("constraint {}: the pin axis is zero", c.name()))?;
                for t in entity_targets(b.model, e)? {
                    let x = sub(b.nodes[t.node], p0);
                    let radial = sub(x, scale(d, dot(x, d)));
                    let Some(radial) = unit(radial) else {
                        continue;
                    };
                    let tangential = cross(d, radial);
                    for (on, dir) in [(mask[0], radial), (mask[1], d), (mask[2], tangential)] {
                        if on {
                            b.case
                                .constraints
                                .push((0..3).map(|a| (3 * t.node + a, dir[a])).collect());
                        }
                    }
                    b.supported.insert(t.node);
                }
            }
        }
        ConstraintTypes::RemoteConstraintType => {
            let center = vec3(c.remote_position);
            let (m, r) = b.couple(&targets, center, true);
            let rot = [
                c.constrained_rotations.x,
                c.constrained_rotations.y,
                c.constrained_rotations.z,
            ];
            for a in 0..3 {
                if mask[a] {
                    b.case.fixed.insert((m, a), 0.0);
                }
                if rot[a] {
                    b.case.fixed.insert((r, a), 0.0);
                }
            }
            for t in &targets {
                b.supported.insert(t.node);
            }
        }
        ConstraintTypes::UnknownConstraintType => {}
    }
    Ok(())
}

// -- loads -------------------------------------------------------------------------------

fn live_loads<'a>(lc: &'a LoadCase, registry: &EntityRegistry) -> Vec<&'a Load> {
    lc.loads()
        .items()
        .iter()
        .filter(|l| {
            l.is_valid()
                && !l.is_suppressed()
                && l.health_status(registry) == HealthStatuses::UpToDateHealthStatus
        })
        .collect()
}

/// The fixed direction of a vector definition (`None` for Normal, which
/// follows each face), scaled by its magnitude.
fn fixed_direction(
    def: &VectorDefinition,
    registry: &EntityRegistry,
    model: &Model,
) -> Result<Option<[f64; 3]>, String> {
    let reference_dir = |r: &EntityRef| -> Result<[f64; 3], String> {
        if let Some((_, d)) = registry.axis_of(r) {
            return unit(vec3(d)).ok_or_else(|| "the reference axis is zero".to_string());
        }
        match r.kind {
            EntityKind::Face => {
                let n = entity_targets(model, r)?
                    .iter()
                    .fold([0.0; 3], |acc, t| add(acc, t.normal));
                unit(n).ok_or_else(|| "the reference face has no normal".to_string())
            }
            EntityKind::Edge => {
                let part = model
                    .part(r.body)
                    .ok_or_else(|| "the reference edge is not in the model".to_string())?;
                let line = part
                    .tess
                    .edges
                    .get(&r.entity)
                    .ok_or_else(|| "the reference edge has no polyline".to_string())?;
                let (first, last) = (line[0], line[line.len() - 1]);
                unit(sub(last, first)).ok_or_else(|| "the reference edge is closed".to_string())
            }
            _ => Err("the direction reference is not a face or an edge".to_string()),
        }
    };
    Ok(match def.kind() {
        VectorDefinitionTypes::NormalVectorDefinitionType => None,
        VectorDefinitionTypes::VectorVectorDefinitionType => {
            Some(def.vector().map_or([0.0; 3], vec3))
        }
        VectorDefinitionTypes::ReferenceVectorDefinitionType => {
            let r = def
                .reference()
                .ok_or_else(|| "the direction has no reference".to_string())?;
            Some(scale(reference_dir(&r)?, def.magnitude()))
        }
        VectorDefinitionTypes::AnglesVectorDefinitionType => {
            let base = match def.reference() {
                Some(r) => reference_dir(&r)?,
                None => [1.0, 0.0, 0.0],
            };
            let ang = def.angles().map_or([0.0; 3], vec3);
            Some(scale(rotate_xyz(base, ang), def.magnitude()))
        }
        VectorDefinitionTypes::UnknownVectorDefinitionType => {
            return Err("the direction is not defined".to_string());
        }
    })
}

/// Rotates `v` about X by `a[0]`, then Y by `a[1]`, then Z by `a[2]`.
fn rotate_xyz(v: [f64; 3], a: [f64; 3]) -> [f64; 3] {
    let (s, c) = a[0].sin_cos();
    let v = [v[0], c * v[1] - s * v[2], s * v[1] + c * v[2]];
    let (s, c) = a[1].sin_cos();
    let v = [c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2]];
    let (s, c) = a[2].sin_cos();
    [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]
}

/// Spreads a force over targets: by weight along a fixed direction, or
/// along each face node's inward normal for a Normal direction.
fn spread_force(b: &mut Builder, targets: &[Target], magnitude: f64, direction: Option<[f64; 3]>) {
    let total: f64 = targets.iter().map(|t| t.weight).sum();
    for t in targets {
        let share = if total > 0.0 {
            t.weight / total
        } else {
            1.0 / targets.len() as f64
        };
        let f = match direction {
            Some(d) => scale(d, share),
            // The area-normal over the total area: a uniform pressure of
            // magnitude / area pushing into the face.
            None if total > 0.0 => scale(t.normal, -magnitude / total),
            None => [0.0; 3],
        };
        b.force(t.node, f);
    }
}

/// The combined body acceleration of the gravity and linear global loads.
fn body_acceleration(loads: &[&Load]) -> [f64; 3] {
    loads
        .iter()
        .filter(|l| {
            matches!(
                l.kind(),
                LoadTypes::GravityLoadType | LoadTypes::LinearGlobalLoadType
            )
        })
        .filter_map(|l| l.acceleration)
        .fold([0.0; 3], |acc, a| add(acc, vec3(a)))
}

fn apply_load(b: &mut Builder, load: &Load, registry: &EntityRegistry) -> Result<(), String> {
    let name = load.name();
    match load.kind() {
        LoadTypes::PressureLoadType | LoadTypes::HydrostaticPressureLoadType => {
            let targets = targets_of(b.model, &load.entities)?;
            for t in &targets {
                b.force(t.node, scale(t.normal, -load.value));
            }
        }
        LoadTypes::ForceLoadType => {
            let def = load
                .definition
                .as_ref()
                .ok_or_else(|| format!("load {name}: the force has no direction"))?;
            let dir = fixed_direction(def, registry, b.model)?;
            if let Some(p) = load.remote_position {
                let targets = targets_of(b.model, &load.entities)?;
                let (m, _) = b.couple(&targets, vec3(p), false);
                let f = dir.ok_or_else(|| {
                    format!("load {name}: a remote force needs a fixed direction")
                })?;
                b.force(m, f);
            } else if load.is_load_per_entity {
                for e in &load.entities {
                    let targets = entity_targets(b.model, e)?;
                    spread_force(b, &targets, def.magnitude(), dir);
                }
            } else {
                let targets = targets_of(b.model, &load.entities)?;
                spread_force(b, &targets, def.magnitude(), dir);
            }
        }
        LoadTypes::MomentLoadType => {
            let def = load
                .definition
                .as_ref()
                .ok_or_else(|| format!("load {name}: the moment has no direction"))?;
            let m_vec = match fixed_direction(def, registry, b.model)? {
                Some(v) => v,
                None => {
                    // Normal: about the faces' mean outward normal.
                    let targets = targets_of(b.model, &load.entities)?;
                    let n = targets.iter().fold([0.0; 3], |acc, t| add(acc, t.normal));
                    scale(
                        unit(n).ok_or_else(|| format!("load {name}: the faces have no normal"))?,
                        def.magnitude(),
                    )
                }
            };
            let targets = targets_of(b.model, &load.entities)?;
            let center = match load.remote_position {
                Some(p) => vec3(p),
                None => centroid(b.model, &targets),
            };
            let (_, r) = b.couple(&targets, center, false);
            b.force(r, m_vec);
        }
        LoadTypes::BearingLoadType => {
            let def = load
                .definition
                .as_ref()
                .ok_or_else(|| format!("load {name}: the bearing load has no direction"))?;
            let f = fixed_direction(def, registry, b.model)?
                .ok_or_else(|| format!("load {name}: a bearing load needs a fixed direction"))?;
            let Some(fdir) = unit(f) else {
                return Ok(());
            };
            let mut weighted = Vec::new();
            for e in &load.entities {
                let (p0, d) = registry
                    .axis_of(e)
                    .map(|(p, d)| (vec3(p), vec3(d)))
                    .ok_or_else(|| {
                        format!("load {name}: a bearing load needs a cylindrical face")
                    })?;
                let d = unit(d).ok_or_else(|| format!("load {name}: the bearing axis is zero"))?;
                for t in entity_targets(b.model, e)? {
                    let x = sub(b.nodes[t.node], p0);
                    let Some(radial) = unit(sub(x, scale(d, dot(x, d)))) else {
                        continue;
                    };
                    let c = dot(radial, fdir);
                    if c > 0.0 {
                        weighted.push(Target {
                            node: t.node,
                            weight: t.weight * c,
                            normal: t.normal,
                        });
                    }
                }
            }
            spread_force(b, &weighted, 0.0, Some(f));
        }
        LoadTypes::AngularGlobalLoadType => apply_angular(b, load, registry)?,
        // Gravity and linear accelerations are combined into the body
        // acceleration; thermal and flow loads do not act on a static
        // stress study.
        _ => {}
    }
    Ok(())
}

fn apply_angular(b: &mut Builder, load: &Load, registry: &EntityRegistry) -> Result<(), String> {
    let name = load.name();
    let mut omega = load.angular_velocity.map_or([0.0; 3], vec3);
    let mut alpha = load.angular_acceleration.map_or([0.0; 3], vec3);
    let mut point = load.axis_location.map_or([0.0; 3], vec3);
    if matches!(
        load.direction_mode,
        AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode
            | AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode
    ) && let Some(r) = load.location_reference
    {
        let axis = if let Some((p, d)) = registry.axis_of(&r) {
            point = vec3(p);
            unit(vec3(d))
        } else {
            let t = entity_targets(b.model, &r)?;
            point = centroid(b.model, &t);
            unit(t.iter().fold([0.0; 3], |acc, t| add(acc, t.normal)))
        }
        .ok_or_else(|| format!("load {name}: the rotation axis is zero"))?;
        let along = |v: [f64; 3]| {
            let n = dot(v, v).sqrt();
            let s = if dot(v, axis) < 0.0 { -1.0 } else { 1.0 };
            scale(axis, s * n)
        };
        omega = along(omega);
        alpha = along(alpha);
    }
    let bodies: BTreeSet<u32> = load.entities.iter().map(|e| e.body).collect();
    let bodies: Vec<u32> = if bodies.is_empty() {
        b.model.parts.iter().map(|p| p.body).collect()
    } else {
        bodies.into_iter().collect()
    };
    for body in bodies {
        let Some(part) = b.model.part(body) else {
            continue;
        };
        let rho = b.model.materials[part.material].density;
        let mesh = &part.mesh.mesh;
        // The consistent loads ∫ −ρ Nᵢ a(x) dV of the rotating frame's
        // acceleration a = ω × (ω × r) + α × r, which varies through the
        // element. A four-node element takes it at its nodes with a quarter
        // of its mass each.
        let mut f = vec![[0.0; 3]; mesh.nodes.len()];
        let accel = |x: [f64; 3]| {
            let r = sub(x, point);
            add(cross(omega, cross(omega, r)), cross(alpha, r))
        };
        for e in 0..mesh.tets.len() {
            let el = fem::element(mesh, e).map_err(|err| err.to_string())?;
            if mesh.is_quadratic() {
                for p in &el.points {
                    let mut x = [0.0; 3];
                    for (&n, ni) in el.nodes.iter().zip(&p.n) {
                        x = add(x, scale(mesh.nodes[n], *ni));
                    }
                    let a = accel(x);
                    for (&n, ni) in el.nodes.iter().zip(&p.n) {
                        f[n] = add(f[n], scale(a, -rho * p.w * ni));
                    }
                }
            } else {
                let m4 = rho * el.volume / 4.0;
                for &n in &el.nodes {
                    f[n] = add(f[n], scale(accel(mesh.nodes[n]), -m4));
                }
            }
        }
        let offset = part.offset;
        for (n, fv) in f.into_iter().enumerate() {
            b.force(n + offset, fv);
        }
    }
    Ok(())
}

fn apply_point_masses(
    b: &mut Builder,
    study: &Study,
    registry: &EntityRegistry,
    acceleration: [f64; 3],
) -> Result<(), String> {
    let Some(masses) = study.point_masses() else {
        return Ok(());
    };
    for (slot, pm) in masses.items().iter().enumerate() {
        if pm.deleted || pm.suppressed {
            continue;
        }
        let entities: Vec<EntityRef> = pm
            .attachments()
            .iter()
            .filter(|e| registry.contains(e))
            .copied()
            .collect();
        if entities.is_empty() {
            continue;
        }
        let targets = targets_of(b.model, &entities)?;
        let base = match (pm.position_type, pm.reference) {
            (PointMassPositionTypes::ReferencePointMassPositionType, Some(r)) => {
                centroid(b.model, &targets_of(b.model, &[r])?)
            }
            (PointMassPositionTypes::AbsolutePointMassPositionType, _) => [0.0; 3],
            _ => centroid(b.model, &targets),
        };
        let (kg, at) = if pm.kind == PointMassTypes::AutomaticPointMassType {
            *b.model
                .automatic_masses
                .get(&slot)
                .ok_or("missing automatic point mass properties")?
        } else {
            (pm.mass, add(base, vec3(pm.offset)))
        };
        let (m, _) = b.couple(&targets, at, false);
        b.case.masses.push((m, kg));
        b.force(m, scale(acceleration, kg));
    }
    Ok(())
}

// -- contacts ----------------------------------------------------------------------------

/// The boundary triangles (global node indices) of a contact side.
fn side_triangles(model: &Model, side: &[EntityRef]) -> Result<Vec<[usize; 3]>, String> {
    let mut out = Vec::new();
    for e in side {
        let part = model
            .part(e.body)
            .ok_or_else(|| format!("body {} is not part of the meshed model", e.body))?;
        let tag = match e.kind {
            EntityKind::Face => Some(part.tess.tag_of(e.entity).ok_or_else(|| {
                format!(
                    "face {} of body {} is not in its tessellation",
                    e.entity, e.body
                )
            })?),
            EntityKind::Body => None,
            _ => return Err("a contact side must be faces or bodies".to_string()),
        };
        for (tri, f) in &part.mesh.boundary {
            if tag.is_none_or(|t| t == *f) {
                out.push(tri.map(|n| n + part.offset));
            }
        }
    }
    Ok(out)
}

fn apply_contact(b: &mut Builder, contact: &Contact, tolerance: f64) -> Result<(), String> {
    let (normal_only, unilateral) = match contact.kind {
        ContactTypes::BondedContactType | ContactTypes::OffsetBondedContactType => (false, false),
        ContactTypes::SlidingContactType => (true, false),
        ContactTypes::SeparationContactType => (true, true),
        ContactTypes::RoughContactType => (false, true),
        ContactTypes::FreeContactType | ContactTypes::UnknownContactType => return Ok(()),
    };
    let primary = side_faces(b.model, &side_triangles(b.model, &contact.primary)?);
    let secondary = side_faces(b.model, &side_triangles(b.model, &contact.secondary)?);
    let tol = contact.max_activation_distance.unwrap_or(tolerance);
    let secondary_nodes: BTreeSet<usize> = secondary
        .iter()
        .flat_map(|f| f.nodes.iter().copied())
        .collect();
    for s in secondary_nodes {
        let Some(SidePoint {
            face,
            bary,
            weights: master,
        }) = closest_point(&b.nodes, s, &primary, tol)
        else {
            continue;
        };
        let Some(n) = face_normal_at(&b.nodes, &primary[face], bary) else {
            continue;
        };
        // The relative motion along `dir`: dir · (u_s − Σ w u_m).
        let row = |dir: [f64; 3]| -> Vec<(usize, f64)> {
            let mut r = Vec::new();
            for k in 0..3 {
                if dir[k] != 0.0 {
                    r.push((3 * s + k, dir[k]));
                    for &(m, w) in &master {
                        r.push((3 * m + k, -w * dir[k]));
                    }
                }
            }
            r
        };
        let normal = row(n);
        let rows = if normal_only {
            vec![normal.clone()]
        } else {
            vec![
                row([1.0, 0.0, 0.0]),
                row([0.0, 1.0, 0.0]),
                row([0.0, 0.0, 1.0]),
            ]
        };
        b.pairs.push(ContactPair {
            rows,
            normal,
            direction: n,
            unilateral,
        });
    }
    Ok(())
}

fn barycentric(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    let v0 = sub(b, a);
    let v1 = sub(c, a);
    let v2 = sub(p, a);
    let d00 = dot(v0, v0);
    let d01 = dot(v0, v1);
    let d11 = dot(v1, v1);
    let d20 = dot(v2, v0);
    let d21 = dot(v2, v1);
    let den = d00 * d11 - d01 * d01;
    if den == 0.0 {
        return [1.0, 0.0, 0.0];
    }
    let v = (d11 * d20 - d01 * d21) / den;
    let w = (d00 * d21 - d01 * d20) / den;
    [1.0 - v - w, v, w]
}

// -- connectors ------------------------------------------------------------------------

fn apply_connector(b: &mut Builder, c: &Connector) -> Result<(), String> {
    match c.kind {
        ConnectorTypes::RigidBodyConnectorType => {
            let anchors = targets_of(b.model, &c.anchor_points)?;
            let mut all = c.anchor_points.clone();
            all.extend_from_slice(&c.dependent_entities);
            let targets = targets_of(b.model, &all)?;
            let center = centroid(
                b.model,
                if anchors.is_empty() {
                    &targets
                } else {
                    &anchors
                },
            );
            let rigid = c.rigid_sub_type != RigidConnectorTypes::InterpolationRigidConnectorType;
            let (m, r) = b.couple(&targets, center, rigid);
            let t = [
                c.fixed_translations.x,
                c.fixed_translations.y,
                c.fixed_translations.z,
            ];
            let rot = [
                c.fixed_rotations.x,
                c.fixed_rotations.y,
                c.fixed_rotations.z,
            ];
            for a in 0..3 {
                if t[a] {
                    b.case.fixed.insert((m, a), 0.0);
                }
                if rot[a] {
                    b.case.fixed.insert((r, a), 0.0);
                }
            }
            if t.iter().chain(&rot).any(|x| *x) {
                for tg in &targets {
                    b.supported.insert(tg.node);
                }
            }
        }
        ConnectorTypes::BoltConnectorType => {
            let head = c
                .bolt_head_location
                .ok_or_else(|| format!("connector {}: the bolt has no head location", c.name))?;
            let nut = c.nut_or_thread_location.ok_or_else(|| {
                format!(
                    "connector {}: the bolt has no nut or thread location",
                    c.name
                )
            })?;
            let head_t = entity_targets(b.model, &head)?;
            let nut_t = entity_targets(b.model, &nut)?;
            let ca = centroid(b.model, &head_t);
            let cb = centroid(b.model, &nut_t);
            let axis = unit(sub(cb, ca))
                .ok_or_else(|| format!("connector {}: the bolt has no length", c.name))?;
            let mut d = c.definition.as_ref().map_or(0.0, |def| def.diameter);
            if d <= 0.0 {
                let mean_r: f64 = head_t
                    .iter()
                    .map(|t| {
                        let x = sub(b.nodes[t.node], ca);
                        dot(
                            sub(x, scale(axis, dot(x, axis))),
                            sub(x, scale(axis, dot(x, axis))),
                        )
                        .sqrt()
                    })
                    .sum::<f64>()
                    / head_t.len() as f64;
                d = 2.0 * mean_r;
            }
            if d.is_nan() || d <= 0.0 {
                return Err(format!(
                    "connector {}: the bolt diameter is not known",
                    c.name
                ));
            }
            let (e, nu) = c
                .custom_material
                .map_or(BOLT_STEEL, |m| (m.0, m.1.min(0.499)));
            let section = BeamSection::round(d, e, nu);
            let (ma, ra) = b.couple(&head_t, ca, true);
            let (mb, rb) = b.couple(&nut_t, cb, true);
            let k = fem::beam_stiffness(ca, cb, &section)
                .ok_or_else(|| format!("connector {}: the bolt has no length", c.name))?;
            let dofs: Vec<usize> = [ma, ra, mb, rb]
                .iter()
                .flat_map(|&n| [3 * n, 3 * n + 1, 3 * n + 2])
                .collect();
            b.case.blocks.push((dofs, k));
            let preload = c.preload.as_ref().and_then(|p| match p.preload_type {
                BoltPreloadTypes::AxialBoltPreloadType => Some(p.preload_value),
                BoltPreloadTypes::TorqueBoltPreloadType if p.torque_coefficient > 0.0 => {
                    Some(p.preload_value / (p.torque_coefficient * d))
                }
                _ => None,
            });
            b.bolts.push(Bolt {
                a: ma,
                b: mb,
                axis,
                stiffness: e * section.area / dist2(ca, cb).sqrt(),
                preload: preload.filter(|p| p.is_finite() && *p > 0.0),
            });
        }
        ConnectorTypes::UnknownConnectorType => {}
    }
    Ok(())
}

// -- rigid-body modes --------------------------------------------------------------------

/// Union-find over nodes.
struct Groups(Vec<usize>);

impl Groups {
    fn find(&mut self, mut x: usize) -> usize {
        while self.0[x] != x {
            self.0[x] = self.0[self.0[x]];
            x = self.0[x];
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra != rb {
            self.0[ra] = rb;
        }
    }
}

/// The connected parts of the case that no support holds: each a node list.
fn free_parts(mesh: &TetMesh, case: &StaticCase, supported: &BTreeSet<usize>) -> Vec<Vec<usize>> {
    let mut g = Groups((0..mesh.nodes.len()).collect());
    for e in 0..mesh.tets.len() {
        let nodes = mesh.element_nodes(e);
        for &n in &nodes[1..] {
            g.union(nodes[0], n);
        }
    }
    let link = |g: &mut Groups, dofs: &mut dyn Iterator<Item = usize>| {
        if let Some(first) = dofs.next() {
            for d in dofs {
                g.union(first / 3, d / 3);
            }
        }
    };
    for c in &case.constraints {
        link(&mut g, &mut c.iter().map(|(d, _)| *d));
    }
    for (dofs, _) in &case.blocks {
        link(&mut g, &mut dofs.iter().copied());
    }
    let mut held: BTreeSet<usize> = supported.iter().map(|&n| g.find(n)).collect();
    for &(n, _) in case.fixed.keys() {
        held.insert(g.find(n));
    }
    let mut parts: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let in_mesh: BTreeSet<usize> = (0..mesh.tets.len())
        .flat_map(|e| mesh.element_nodes(e))
        .collect();
    for &n in &in_mesh {
        let root = g.find(n);
        if !held.contains(&root) {
            parts.entry(root).or_default().push(n);
        }
    }
    parts.into_values().collect()
}

/// Adds a statically determinate support to a free part: three components
/// at one node, two at a far node and one at a third node off their line.
fn determinate_support(nodes: &[[f64; 3]], part: &[usize], case: &mut StaticCase) {
    let a = part[0];
    let far = |from: &dyn Fn(usize) -> f64| {
        part.iter()
            .copied()
            .max_by(|&x, &y| from(x).total_cmp(&from(y)))
            .unwrap_or(a)
    };
    let b = far(&|n| dist2(nodes[n], nodes[a]));
    let ab = sub(nodes[b], nodes[a]);
    let line_dist = |n: usize| {
        let x = sub(nodes[n], nodes[a]);
        let c = cross(x, ab);
        dot(c, c)
    };
    let c = far(&line_dist);
    for k in 0..3 {
        case.fixed.insert((a, k), 0.0);
    }
    let Some(e1) = unit(ab) else {
        return;
    };
    let normal = unit(cross(ab, sub(nodes[c], nodes[a])));
    let e2 = normal.map_or_else(
        || {
            let helper = if e1[0].abs() < 0.9 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 1.0, 0.0]
            };
            unit(cross(e1, helper)).unwrap_or([0.0, 0.0, 1.0])
        },
        |n| cross(n, e1),
    );
    let e3 = cross(e1, e2);
    for dir in [e2, e3] {
        case.constraints
            .push((0..3).map(|k| (3 * b + k, dir[k])).collect());
    }
    if let Some(n) = normal {
        case.constraints
            .push((0..3).map(|k| (3 * c + k, n[k])).collect());
    }
}

/// Removes the least-squares rigid motion of each part from `u`.
fn remove_rigid_motion(nodes: &[[f64; 3]], parts: &[Vec<usize>], u: &mut [[f64; 3]]) {
    for part in parts {
        let n = part.len() as f64;
        let c = part
            .iter()
            .fold([0.0; 3], |acc, &i| add(acc, scale(nodes[i], 1.0 / n)));
        let t = part
            .iter()
            .fold([0.0; 3], |acc, &i| add(acc, scale(u[i], 1.0 / n)));
        // θ from J θ = Σ d × (u − t), J = Σ (|d|² I − d dᵀ).
        let mut j = [[0.0; 3]; 3];
        let mut rhs = [0.0; 3];
        for &i in part {
            let d = sub(nodes[i], c);
            for p in 0..3 {
                for q in 0..3 {
                    j[p][q] += if p == q { dot(d, d) } else { 0.0 } - d[p] * d[q];
                }
            }
            rhs = add(rhs, cross(d, sub(u[i], t)));
        }
        let theta = solve3(j, rhs).unwrap_or([0.0; 3]);
        for &i in part {
            let d = sub(nodes[i], c);
            u[i] = sub(sub(u[i], t), cross(theta, d));
        }
    }
}

fn solve3(m: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = dot(m[0], cross(m[1], m[2]));
    let scale_ = m.iter().flatten().fold(0.0_f64, |a, v| a.max(v.abs()));
    if scale_ == 0.0 || det.abs() <= 1e-12 * scale_.powi(3) {
        return None;
    }
    let cols = |k: usize| [m[0][k], m[1][k], m[2][k]];
    let (c0, c1, c2) = (cols(0), cols(1), cols(2));
    Some([
        dot(b, cross(c1, c2)) / det,
        dot(c0, cross(b, c2)) / det,
        dot(c0, cross(c1, b)) / det,
    ])
}

// -- the solve of one load case ----------------------------------------------------------

/// The solved state of one load case, trimmed to the mesh nodes.
struct CaseResult {
    displacement: Vec<[f64; 3]>,
    stress: Vec<[f64; 6]>,
    point_stress: Vec<Vec<[f64; 6]>>,
    von_mises: Vec<f64>,
    safety_factor: Vec<f64>,
    reactions: Vec<[f64; 3]>,
    iterations: usize,
}

/// The contact search tolerance of the study: the contact detection
/// tolerance when set (at least a thousandth of an element), else half an
/// element.
fn contact_tolerance(study: &Study, model: &Model) -> f64 {
    let settings = study.settings();
    let t = settings.general.contact_detection_tolerance();
    if t > 0.0 {
        t.max(model.size * 1e-3)
    } else {
        model.size / 2.0
    }
}

/// The structural case of load case `lc`: its supports, then (with
/// `with_loads`) its loads, body accelerations and point-mass weights, then
/// the study's contacts and connectors. Point masses are always coupled and
/// carried as nodal masses.
fn structural_builder<'a>(
    study: &Study,
    registry: &EntityRegistry,
    model: &'a Model,
    lc: &LoadCase,
    with_loads: bool,
) -> Result<Builder<'a>, String> {
    let mut b = Builder::new(model);
    for c in live_constraints(lc, registry) {
        apply_constraint(&mut b, c, registry)
            .map_err(|e| format!("constraint {}: {e}", c.name()))?;
    }
    let mut acceleration = [0.0; 3];
    if with_loads {
        let loads = live_loads(lc, registry);
        for l in &loads {
            apply_load(&mut b, l, registry).map_err(|e| format!("load {}: {e}", l.name()))?;
        }
        acceleration = body_acceleration(&loads);
        if acceleration.iter().any(|c| *c != 0.0) {
            b.case.acceleration = Some(acceleration);
        }
    }
    apply_point_masses(&mut b, study, registry, acceleration)?;
    let tolerance = contact_tolerance(study, model);
    for contact in study.contacts().items() {
        if contact.deleted || contact.is_suppressed() {
            continue;
        }
        apply_contact(&mut b, contact, tolerance)
            .map_err(|e| format!("contact {}: {e}", contact.name))?;
    }
    if let Some(connectors) = study.connectors() {
        for c in connectors.items() {
            if c.deleted || c.is_suppressed() {
                continue;
            }
            apply_connector(&mut b, c)?;
        }
    }
    Ok(b)
}

/// Solves a structural case with an optional initial strain per element:
/// the rigid-body-mode supports (when the study asks for them), the contact
/// active set and the bolt preloads. Returns the result over the mesh nodes,
/// and the finished mesh and case (with the settled contact ties), which the
/// buckling analysis reuses.
fn solve_structural(
    study: &Study,
    b: &Builder,
    lc: &LoadCase,
    initial_strain: Vec<Vec<[f64; 6]>>,
    messages: &mut Vec<SolveDetailsMessage>,
) -> Result<(CaseResult, TetMesh, StaticCase), String> {
    let model = b.model;
    let mut active: Vec<bool> = vec![true; b.pairs.len()];
    let (mesh, mut base) = b.finish();
    base.initial_strain = initial_strain;
    let mut rigid_parts = Vec::new();
    if study.settings().general.remove_rigid_body_modes {
        let mut probe = base.clone();
        for pair in &b.pairs {
            probe.constraints.extend(pair.rows.iter().cloned());
        }
        rigid_parts = free_parts(&mesh, &probe, &b.supported);
        for part in &rigid_parts {
            determinate_support(&mesh.nodes, part, &mut base);
        }
    }
    let mut pass = 0;
    let (result, final_case) = loop {
        pass += 1;
        let mut case = base.clone();
        let mut first_row = vec![usize::MAX; b.pairs.len()];
        for (p, pair) in b.pairs.iter().enumerate() {
            if active[p] {
                first_row[p] = case.constraints.len();
                case.constraints.extend(pair.rows.iter().cloned());
            }
        }
        let result = solve_with_preloads(&mesh, model, &case, &b.bolts)?;
        // A tied pair is released when its tie pulls (a positive normal
        // multiplier: the tie holds the secondary back against separation);
        // a released pair is re-tied when it penetrates.
        let normal_force = |p: usize| -> f64 {
            let pair = &b.pairs[p];
            let start = first_row[p];
            if pair.rows.len() == 1 {
                result.multipliers[start]
            } else {
                (0..3)
                    .map(|k| result.multipliers[start + k] * pair.direction[k])
                    .sum()
            }
        };
        let force_scale = result
            .multipliers
            .iter()
            .fold(0.0_f64, |m, v| m.max(v.abs()));
        let mut changed = false;
        for (p, pair) in b.pairs.iter().enumerate() {
            if !pair.unilateral {
                continue;
            }
            let want = if active[p] {
                normal_force(p) <= 1e-9 * force_scale
            } else {
                let gap: f64 = pair
                    .normal
                    .iter()
                    .map(|&(dof, c)| c * result.displacement[dof / 3][dof % 3])
                    .sum();
                gap < -model.size * 1e-9
            };
            if want != active[p] {
                active[p] = want;
                changed = true;
            }
        }
        if !changed {
            break (result, case);
        }
        if pass >= MAX_CONTACT_PASSES {
            messages.push(warning(format!(
                "Load case {}: the contact state did not settle in {MAX_CONTACT_PASSES} passes",
                lc.name()
            )));
            break (result, case);
        }
    };
    let n = model.node_count;
    let mut displacement: Vec<[f64; 3]> = result.displacement[..n].to_vec();
    remove_rigid_motion(&mesh.nodes, &rigid_parts, &mut displacement);
    let mut reactions = vec![[0.0; 3]; n];
    for (node, f) in &result.reactions {
        if *node < n {
            reactions[*node] = *f;
        }
    }
    Ok((
        CaseResult {
            displacement,
            stress: result.stress,
            point_stress: result.point_stress,
            von_mises: result.nodal_von_mises[..n].to_vec(),
            safety_factor: result.safety_factor,
            reactions,
            iterations: result.iterations,
        },
        mesh,
        final_case,
    ))
}

/// Solves the case with every bolt preload met: one base solve plus one
/// unit pre-shortening solve per preloaded bolt give the bolt forces as a
/// linear function of the pre-shortenings, which are then chosen so each
/// preloaded bolt carries its preload; a final solve applies them.
fn solve_with_preloads(
    mesh: &TetMesh,
    model: &Model,
    case: &StaticCase,
    bolts: &[Bolt],
) -> Result<fem::StaticResult, String> {
    let solve = |case: &StaticCase| {
        fem::solve_static(mesh, &model.materials, case).map_err(|e| e.to_string())
    };
    let preloaded: Vec<&Bolt> = bolts.iter().filter(|b| b.preload.is_some()).collect();
    if preloaded.is_empty() {
        return solve(case);
    }
    let tension = |r: &fem::StaticResult, bolt: &Bolt, shortening: f64| {
        let ua = r.displacement[bolt.a];
        let ub = r.displacement[bolt.b];
        bolt.stiffness * (dot(sub(ub, ua), bolt.axis) + shortening)
    };
    let with = |shortenings: &[f64]| {
        let mut c = case.clone();
        for (bolt, &s) in preloaded.iter().zip(shortenings) {
            let f = scale(bolt.axis, bolt.stiffness * s);
            c.forces.push((bolt.a, f));
            c.forces.push((bolt.b, scale(f, -1.0)));
        }
        c
    };
    let m = preloaded.len();
    let base = solve(case)?;
    let n0: Vec<f64> = preloaded.iter().map(|b| tension(&base, b, 0.0)).collect();
    // a[i][j]: the change in bolt i's tension per unit shortening of bolt j.
    let mut a = vec![vec![0.0; m]; m];
    for j in 0..m {
        let mut s = vec![0.0; m];
        s[j] = 1.0;
        let r = solve(&with(&s))?;
        for i in 0..m {
            let own = if i == j { 1.0 } else { 0.0 };
            a[i][j] = tension(&r, preloaded[i], own) - n0[i];
        }
    }
    let rhs: Vec<f64> = preloaded
        .iter()
        .zip(&n0)
        .map(|(b, n)| b.preload.unwrap_or(0.0) - n)
        .collect();
    // A bolt whose own pre-shortening barely changes its tension clamps
    // nothing: its parts move freely and no preload can build up.
    for (i, bolt) in preloaded.iter().enumerate() {
        if a[i][i].abs() < 1e-6 * bolt.stiffness {
            return Err(
                "the bolt preloads cannot be met: a preloaded bolt clamps nothing".to_string(),
            );
        }
    }
    let s = solve_dense(a, rhs).ok_or_else(|| "the bolt preloads cannot be met".to_string())?;
    solve(&with(&s))
}

fn solve_dense(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for c in 0..n {
        let p = (c..n).max_by(|&x, &y| a[x][c].abs().total_cmp(&a[y][c].abs()))?;
        if a[p][c] == 0.0 || !a[p][c].is_finite() {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in 0..n {
            if r != c {
                let f = a[r][c] / a[c][c];
                for k in c..n {
                    a[r][k] -= f * a[c][k];
                }
                b[r] -= f * b[c];
            }
        }
    }
    Some((0..n).map(|i| b[i] / a[i][i]).collect())
}

// -- the results -------------------------------------------------------------------------

/// The mesh as a standard ASCII VTK XML unstructured grid of linear
/// tetrahedra (cell type 10), readable by common VTK tools.
fn mesh_vtu(model: &Model) -> Vec<u8> {
    use std::fmt::Write as _;
    let nodes = &model.mesh.nodes[..model.node_count];
    let mut s = String::new();
    s.push_str("<?xml version=\"1.0\"?>\n");
    s.push_str(
        "<VTKFile type=\"UnstructuredGrid\" version=\"1.0\" byte_order=\"LittleEndian\" \
         header_type=\"UInt64\">\n  <UnstructuredGrid>\n",
    );
    let _ = writeln!(
        s,
        "    <Piece NumberOfPoints=\"{}\" NumberOfCells=\"{}\">",
        nodes.len(),
        model.mesh.tets.len()
    );
    s.push_str(
        "      <Points>\n        <DataArray type=\"Float64\" NumberOfComponents=\"3\" \
         format=\"ascii\">",
    );
    for (i, p) in nodes.iter().enumerate() {
        let sep = if i == 0 { "" } else { " " };
        let _ = write!(s, "{sep}{:e} {:e} {:e}", p[0], p[1], p[2]);
    }
    s.push_str("</DataArray>\n      </Points>\n      <Cells>\n");
    // Four-node cells are VTK tetrahedra (type 10); ten-node cells are VTK
    // quadratic tetrahedra (type 24), whose node order (corners, then the
    // edges 1–2, 2–3, 3–1, 1–4, 2–4, 3–4) is the mesh's.
    let (per_cell, cell_type) = if model.mesh.is_quadratic() {
        (10, "24")
    } else {
        (4, "10")
    };
    s.push_str("        <DataArray type=\"Int64\" Name=\"connectivity\" format=\"ascii\">");
    for e in 0..model.mesh.tets.len() {
        for (k, n) in model.mesh.element_nodes(e).iter().enumerate() {
            let sep = if e == 0 && k == 0 { "" } else { " " };
            let _ = write!(s, "{sep}{n}");
        }
    }
    s.push_str(
        "</DataArray>\n        <DataArray type=\"Int64\" Name=\"offsets\" format=\"ascii\">",
    );
    for i in 0..model.mesh.tets.len() {
        let sep = if i == 0 { "" } else { " " };
        let _ = write!(s, "{sep}{}", per_cell * (i + 1));
    }
    s.push_str("</DataArray>\n        <DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">");
    for i in 0..model.mesh.tets.len() {
        let sep = if i == 0 { "" } else { " " };
        let _ = write!(s, "{sep}{cell_type}");
    }
    s.push_str("</DataArray>\n      </Cells>\n    </Piece>\n  </UnstructuredGrid>\n</VTKFile>\n");
    s.into_bytes()
}

/// One result field of a run.
enum Field {
    Scalar(String, Vec<f64>),
    Vector(String, Vec<[f64; 3]>),
    Tensor(String, Vec<[f64; 6]>),
    Displacement(String, Vec<[f64; 3]>),
}

/// The fields of a solved structural case, named after the case.
fn structural_fields(case: &str, r: &CaseResult) -> Vec<Field> {
    vec![
        Field::Displacement(format!("{case}: Displacement"), r.displacement.clone()),
        Field::Tensor(format!("{case}: Stress"), r.stress.clone()),
        Field::Scalar(format!("{case}: Von Mises"), r.von_mises.clone()),
        Field::Scalar(format!("{case}: Safety Factor"), r.safety_factor.clone()),
        Field::Vector(format!("{case}: Reaction Force"), r.reactions.clone()),
    ]
}

/// Stores the mesh as a fragment blob and, after a solve, replaces the
/// result fields with `fields`.
fn attach(
    sims: &mut Simulations,
    pos: usize,
    model: &Model,
    fields: Option<Vec<Field>>,
) -> Result<(), String> {
    let vtu = mesh_vtu(model);
    let db = sims.study_at_mut(pos).mesh_db_mut();
    if fields.is_none() {
        db.pin_field_grid().map_err(|e| e.message().to_owned())?;
    }
    let fragment = db.make_mesh_fragment();
    db.write_mesh_fragment_blob(fragment.id, &vtu)
        .map_err(|e| e.message().to_string())?;
    let Some(fields) = fields else {
        return Ok(());
    };
    db.reset_fields();
    let v = |p: &[f64; 3]| Vector3::new(p[0], p[1], p[2]);
    for field in fields {
        match field {
            Field::Scalar(name, values) => {
                db.make_scalar_field(&name, values);
            }
            Field::Vector(name, values) => {
                db.make_vector_field(&name, values.iter().map(v).collect());
            }
            Field::Tensor(name, values) => {
                db.make_tensor2_field(&name, values);
            }
            Field::Displacement(name, values) => {
                db.make_displacement_field(&name, values.iter().map(v).collect());
            }
        }
    }
    // A complete in-process run builds its own mesh even if the user
    // skipped the separate mesh preview. Its fields index this fragment.
    sims.study_at_mut(pos)
        .set_mesh_state(crate::StudyMeshStates::UpToDateMeshState);
    Ok(())
}

// -- vector helpers --------------------------------------------------------------------

fn vec3(v: Vector3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dist2(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = sub(a, b);
    dot(d, d)
}

fn unit(a: [f64; 3]) -> Option<[f64; 3]> {
    let n = dot(a, a).sqrt();
    (n > 0.0 && n.is_finite()).then(|| scale(a, 1.0 / n))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::document::Studies;
    use crate::enums::{StudyMeshStates, StudyResultStates};
    use crate::reference::FaceSurface;
    use crate::results::FieldValues;
    use crate::values::AxisMaskDefinition;

    /// Steel in the internal units: kg/cm³, kg/(cm·s²).
    fn steel() -> Material {
        Material::new("Steel".into(), "Metal".into(), 7.85e-3, 2.0e9, 2.5e6, 4.0e6)
    }

    const E: f64 = 2.0e9;

    /// Adds a box body with its six planar faces (x-min, x-max, y-min,
    /// y-max, z-min, z-max), tessellation and design material.
    fn add_box(sims: &mut Simulations, min: [f64; 3], max: [f64; 3]) -> (u32, [EntityRef; 6]) {
        let reg = sims.registry_mut();
        let body = reg.add_body();
        let faces: [EntityRef; 6] = std::array::from_fn(|_| {
            reg.add_face_with_surface(body, FaceSurface::Planar)
                .unwrap()
        });
        let surface = tetmesh::box_surface(min, max);
        let ids: Vec<u64> = surface
            .face_of
            .iter()
            .map(|&t| faces[t as usize].entity)
            .collect();
        assert!(reg.set_body_tessellation(body, surface.vertices, surface.triangles, &ids));
        assert!(reg.set_design_material(body, steel()));
        (body, faces)
    }

    /// A static study with the default case's gravity load suppressed.
    fn static_study(sims: &mut Simulations) -> usize {
        Studies::model(0)
            .add(StudyTypes::LinearStaticStressStudyType, "", sims)
            .expect("add study");
        let pos = sims.studies.len() - 1;
        for l in &mut sims.study_at_mut(pos).load_cases_mut().items_mut()[0]
            .loads_mut()
            .items
        {
            l.suppressed = true;
        }
        pos
    }

    #[test]
    fn explicit_automatic_mass_requires_a_real_center_of_gravity() {
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3};
        let mut sims = Simulations::new();
        let (_, faces) = add_box(&mut sims, [0.; 3], [1.; 3]);
        let bounds = OrientedBoundingBox3D::create(
            Point3::new(7., 0.5, 0.5),
            Vector3::X,
            Vector3::Y,
            1.,
            1.,
            1.,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&bounds).unwrap();
        let source = sims.registry_mut().add_brep_body(0, body).body;
        let pos = static_study(&mut sims);
        let id = sims.study_at(pos).id();
        sims.edit_inputs(id, |t, r| {
            let mut input = t
                .point_masses()
                .unwrap()
                .automatic_input(vec![EntityRef::body(source)], vec![faces[0]], r)
                .unwrap();
            input.set_mass(5.);
            t.add_point_mass(&input, r)
        })
        .unwrap();
        let t = sims.study_at(pos);
        let model = build_model(t, sims.registry()).unwrap();
        let mut b = Builder::new(&model);
        apply_point_masses(&mut b, t, sims.registry(), [0., 0., -981.]).unwrap();
        let (node, kg) = b.case.masses[0];
        assert_eq!(kg, 5.);
        assert!((b.nodes[node][0] - 7.).abs() < 1e-10);
        let mut incomplete = steel();
        incomplete.density = 0.;
        assert!(sims.registry_mut().set_design_material(source, incomplete));
        let model = build_model(sims.study_at(pos), sims.registry()).unwrap();
        let (kg, at) = model.automatic_masses[&0];
        assert_eq!(kg, 5.);
        assert!((at[0] - 7.).abs() < 1e-10);
        // The centroid of several bodies is underdetermined without
        // their relative densities, even when their total mass is known.
        let second = sims
            .registry_mut()
            .add_brep_body(0, TemporaryBRepManager::get().create_box(&bounds).unwrap())
            .body;
        sims.edit_inputs(id, |t, _| {
            t.point_masses_mut().unwrap().items_mut()[0]
                .set_bodies(vec![EntityRef::body(source), EntityRef::body(second)])
        })
        .unwrap();
        assert!(build_model(sims.study_at(pos), sims.registry()).is_err());
    }

    #[test]
    fn automatic_mass_replaces_only_the_source_and_couples_at_its_center() {
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3};
        let mut sims = Simulations::new();
        let (base, faces) = add_box(&mut sims, [0.; 3], [1.; 3]);
        let bounds = OrientedBoundingBox3D::create(
            Point3::new(3., 0.5, 0.5),
            Vector3::X,
            Vector3::Y,
            1.,
            1.,
            1.,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&bounds).unwrap();
        let source = sims.registry_mut().add_brep_body(0, body).body;
        assert!(sims.registry_mut().set_design_material(source, steel()));
        let pos = static_study(&mut sims);
        let id = sims.study_at(pos).id();
        sims.edit_inputs(id, |t, r| {
            let spec = t
                .point_masses()
                .unwrap()
                .automatic_input(vec![EntityRef::body(source)], vec![faces[1]], r)
                .unwrap();
            t.add_point_mass(&spec, r)
        })
        .unwrap();
        let t = sims.study_at(pos);
        let model = build_model(t, sims.registry()).unwrap();
        assert_eq!(model.parts.len(), 1);
        assert!(model.part(base).is_some());
        let mut b = Builder::new(&model);
        apply_point_masses(&mut b, t, sims.registry(), [0., 0., -981.]).unwrap();
        assert_eq!(b.case.masses.len(), 1);
        let (node, kg) = b.case.masses[0];
        assert!((kg - steel().density()).abs() < 1e-10);
        assert!((b.nodes[node][0] - 3.).abs() < 1e-10);
        assert!((b.nodes[node][1] - 0.5).abs() < 1e-10);
        sims.edit_inputs(id, |t, _| {
            t.point_masses_mut().unwrap().items_mut()[0].set_suppressed(true)
        })
        .unwrap();
        assert_eq!(
            build_model(sims.study_at(pos), sims.registry())
                .unwrap()
                .parts
                .len(),
            2
        );
    }

    #[test]
    fn registered_cad_block_and_plate_mesh_without_an_input_triangulation() {
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3};
        for (width, thickness, corners, elements, quadratic) in
            [(2., 1., 66, 120, 315), (10., 0.1, 882, 2400, 5043)]
        {
            let mut sims = Simulations::new();
            let bounds = OrientedBoundingBox3D::create(
                Point3::ORIGIN,
                Vector3::X,
                Vector3::Y,
                10.,
                width,
                thickness,
            )
            .unwrap();
            let brep = TemporaryBRepManager::get().create_box(&bounds).unwrap();
            let entities = sims.registry_mut().add_brep_body(0, brep);
            assert!(
                sims.registry_mut()
                    .set_design_material(entities.body, steel())
            );
            let pos = static_study(&mut sims);
            let model = build_model(sims.study_at(pos), sims.registry()).unwrap();
            let part = &model.parts[0];
            assert_eq!(part.mesh.mesh.tets.len(), elements);
            assert_eq!(part.mesh.mesh.nodes.len(), quadratic);
            let nodes: BTreeSet<_> = part.mesh.mesh.tets.iter().flatten().collect();
            assert_eq!(nodes.len(), corners);
            let v: f64 = (0..elements).map(|i| part.mesh.mesh.volume(i)).sum();
            assert!((v - 10. * width * thickness).abs() < 1e-7);
            assert_eq!(part.tess.edges.len(), 12);
            assert_eq!(part.tess.vertices.len(), 8);
            for face in &entities.faces {
                let tag = part.tess.tag_of(face.entity).unwrap();
                assert!(!part.mesh.nodes_of_face(tag).is_empty());
            }
        }
    }

    #[test]
    fn registered_cad_through_hole_keeps_its_wall_and_open_ends() {
        use cw_brep::{BooleanType, OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3};
        let mut sims = Simulations::new();
        let mgr = TemporaryBRepManager::get();
        let bounds =
            OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 10., 2., 1.)
                .unwrap();
        let mut block = mgr.create_box(&bounds).unwrap();
        let tool = mgr
            .create_cylinder_or_cone(Point3::new(0., 0., -1.), 0.5, Point3::new(0., 0., 1.), 0.5)
            .unwrap();
        assert!(
            mgr.boolean_operation(
                Some(&mut block),
                Some(&tool),
                BooleanType::Difference.to_raw()
            )
            .unwrap()
        );
        let entities = sims.registry_mut().add_brep_body(0, block);
        assert!(
            sims.registry_mut()
                .set_design_material(entities.body, steel())
        );
        let pos = static_study(&mut sims);
        let model = build_model(sims.study_at(pos), sims.registry()).unwrap();
        let part = &model.parts[0];
        let mesh = &part.mesh.mesh;
        let mut volume = 0.;
        for (i, tet) in mesh.tets.iter().enumerate() {
            assert!(mesh.volume(i) > 0.);
            volume += mesh.volume(i);
            for &v in tet {
                let [x, y, z] = mesh.nodes[v];
                assert!((z.abs() - 0.5).abs() < 1e-7);
                assert!(x.hypot(y) >= 0.5 - 1e-7);
            }
        }
        assert!(
            (volume - (20. - std::f64::consts::FRAC_PI_4)).abs() < 0.1,
            "{volume}"
        );
        for face in &entities.faces {
            let tag = part.tess.tag_of(face.entity).unwrap();
            assert!(!part.mesh.nodes_of_face(tag).is_empty());
        }
        let geometry = sims.registry().geometry(entities.body).unwrap();
        let wall = geometry
            .faces
            .iter()
            .find(|&(_, id)| {
                matches!(
                    geometry.brep.face(*id).unwrap().surface,
                    cw_geom::Surface::Cylinder(_)
                )
            })
            .unwrap()
            .0;
        let tag = part.tess.tag_of(*wall).unwrap();
        for v in part.mesh.nodes_of_face(tag) {
            let [x, y, _] = mesh.nodes[v];
            assert!(
                (x.hypot(y) - 0.5).abs() < 1e-7,
                "wall node {:?}",
                mesh.nodes[v]
            );
        }
        let cap_nodes = |m: &crate::fem::TetMesh| {
            m.tets
                .iter()
                .flatten()
                .copied()
                .filter(|&i| (m.nodes[i][2] + 0.5).abs() < 1e-7)
                .collect::<BTreeSet<_>>()
                .len()
        };
        set_absolute_size(&mut sims, pos, 0.4);
        let refined = build_model(sims.study_at(pos), sims.registry()).unwrap();
        let finer = &refined.parts[0].mesh.mesh;
        assert!(cap_nodes(finer) > cap_nodes(mesh));
        assert!(finer.tets.len() > 2 * mesh.tets.len());
    }

    #[test]
    fn registered_cad_sphere_has_a_closed_curved_boundary() {
        use cw_math::Point3;
        let mut sims = Simulations::new();
        let center = Point3::new(1., -3., 5.);
        let sphere = cw_brep::TemporaryBRepManager::get()
            .create_sphere(center, 2.)
            .unwrap();
        let entities = sims.registry_mut().add_brep_body(0, sphere);
        assert!(
            sims.registry_mut()
                .set_design_material(entities.body, steel())
        );
        let pos = static_study(&mut sims);
        let model = build_model(sims.study_at(pos), sims.registry()).unwrap();
        let part = &model.parts[0];
        let mesh = &part.mesh.mesh;
        let volume: f64 = (0..mesh.tets.len())
            .map(|i| {
                assert!(mesh.volume(i) > 0.);
                mesh.volume(i)
            })
            .sum();
        let reference = std::f64::consts::PI * 32. / 3.;
        assert!((volume / reference - 1.).abs() < 0.05, "{volume}");
        for v in part.mesh.boundary_nodes() {
            let [x, y, z] = mesh.nodes[v];
            assert!(
                ((Point3::new(x, y, z) - center).length() - 2.).abs() < 1e-7,
                "{:?}",
                mesh.nodes[v]
            );
        }
    }

    fn set_absolute_size(sims: &mut Simulations, pos: usize, size: f64) {
        let mut s = sims.study_at(pos).settings();
        s.mesh
            .set_element_size_determination_type(
                ElementSizeDeterminationTypes::AbsoluteElementSizeDeterminationType,
            )
            .unwrap();
        s.mesh.set_absolute_element_size(size).unwrap();
        sims.study_at_mut(pos).commit_settings(&s).unwrap();
    }

    fn fix(sims: &mut Simulations, pos: usize, entities: Vec<EntityRef>) {
        let reg = sims.registry().clone();
        let cs = sims.study_at_mut(pos).load_cases_mut().items_mut()[0].constraints_mut();
        let input = cs.create_fixed_constraint_input(entities, None);
        cs.add(Some(&input), &reg).expect("fixed constraint");
    }

    fn frictionless(sims: &mut Simulations, pos: usize, entities: Vec<EntityRef>) {
        let reg = sims.registry().clone();
        let cs = sims.study_at_mut(pos).load_cases_mut().items_mut()[0].constraints_mut();
        let input = cs.create_frictionless_constraint_input(entities);
        cs.add(Some(&input), &reg).expect("frictionless constraint");
    }

    fn pressure(sims: &mut Simulations, pos: usize, face: EntityRef, p: f64) {
        let reg = sims.registry().clone();
        let loads = sims.study_at_mut(pos).load_cases_mut().items_mut()[0].loads_mut();
        let input = loads.create_pressure_load_input(vec![face], p).unwrap();
        loads.add(Some(&input), &reg).expect("pressure");
    }

    fn force(sims: &mut Simulations, pos: usize, faces: Vec<EntityRef>, f: [f64; 3], per: bool) {
        let reg = sims.registry().clone();
        let loads = sims.study_at_mut(pos).load_cases_mut().items_mut()[0].loads_mut();
        let def = VectorDefinition::create_by_vector(Vector3::new(f[0], f[1], f[2])).unwrap();
        let input = loads.create_force_load_input(faces, def).unwrap();
        loads.add(Some(&input), &reg).expect("force");
        let last = loads.items.len() - 1;
        loads.items[last].set_is_load_per_entity(per).unwrap();
    }

    fn scalar(sims: &Simulations, pos: usize, name: &str) -> Vec<f64> {
        let field = sims
            .study_at(pos)
            .mesh_db()
            .fields()
            .iter()
            .find(|f| f.name == name)
            .unwrap_or_else(|| panic!("field {name}"));
        match &field.values {
            FieldValues::Scalar(v) => v.clone(),
            other => panic!("{other:?}"),
        }
    }

    fn vectors(sims: &Simulations, pos: usize, name: &str) -> Vec<[f64; 3]> {
        let field = sims
            .study_at(pos)
            .mesh_db()
            .fields()
            .iter()
            .find(|f| f.name == name)
            .unwrap_or_else(|| panic!("field {name}"));
        match &field.values {
            FieldValues::Vector(v) | FieldValues::Displacement(v) => {
                v.iter().map(|p| [p.x, p.y, p.z]).collect()
            }
            other => panic!("{other:?}"),
        }
    }

    /// The mean position and x displacement of the mesh nodes within a
    /// third of an element of the plane `x`.
    fn slab(model: &Model, u: &[[f64; 3]], x: f64) -> (f64, f64) {
        let at: Vec<usize> = (0..model.node_count)
            .filter(|&n| (model.mesh.nodes[n][0] - x).abs() <= model.size / 3.0)
            .collect();
        assert!(!at.is_empty(), "no nodes near x = {x}");
        let k = at.len() as f64;
        (
            at.iter().map(|&n| model.mesh.nodes[n][0]).sum::<f64>() / k,
            at.iter().map(|&n| u[n][0]).sum::<f64>() / k,
        )
    }

    /// The mean x displacement of the nodes near the plane `x`.
    fn mean_ux_at(model: &Model, u: &[[f64; 3]], x: f64) -> f64 {
        slab(model, u, x).1
    }

    fn run_ok(sims: &mut Simulations, pos: usize) -> Outcome {
        let outcome = run(sims, pos, false);
        assert!(
            !outcome.failed,
            "{:?}",
            outcome
                .messages
                .iter()
                .map(|m| m.message().to_string())
                .collect::<Vec<_>>()
        );
        outcome
    }

    fn model_of(sims: &Simulations, pos: usize) -> Model {
        build_model(sims.study_at(pos), sims.registry()).unwrap()
    }

    /// A parabolic study (the default) meshes with ten-node elements and a
    /// linear one with four-node elements; both solve the bar in tension.
    #[test]
    fn element_order_selects_the_element() {
        for (order, quadratic) in [
            (ElementOrderTypes::ParabolicElementOrderType, true),
            (ElementOrderTypes::LinearElementOrderType, false),
        ] {
            let mut sims = Simulations::new();
            let (_, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
            let pos = static_study(&mut sims);
            set_absolute_size(&mut sims, pos, 0.5);
            let mut s = sims.study_at(pos).settings();
            s.mesh.set_element_order_type(order).unwrap();
            sims.study_at_mut(pos).commit_settings(&s).unwrap();
            frictionless(&mut sims, pos, vec![f[0], f[2], f[4]]);
            pressure(&mut sims, pos, f[1], -1000.0);
            run_ok(&mut sims, pos);
            let model = model_of(&sims, pos);
            assert_eq!(model.mesh.is_quadratic(), quadratic);
            let case = sims.study_at(pos).load_cases().items()[0]
                .name()
                .to_string();
            let u = vectors(&sims, pos, &format!("{case}: Displacement"));
            let tip = mean_ux_at(&model, &u, 10.0);
            let exact = 1000.0 * 10.0 / E;
            assert!(
                (tip - exact).abs() < 1e-3 * exact,
                "{order:?}: {tip} {exact}"
            );
        }
    }

    /// A 10 × 1 × 1 cm bar with its x-min, y-min and z-min faces on
    /// frictionless supports and its x-max face pulled by a pressure of
    /// −1000 is in exact uniaxial tension: σ = 1000 everywhere, the end moves
    /// σL/E, and the reactions balance the load.
    #[test]
    fn frictionless_bar_in_tension_is_exact() {
        let mut sims = Simulations::new();
        let (_, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
        let pos = static_study(&mut sims);
        set_absolute_size(&mut sims, pos, 0.5);
        frictionless(&mut sims, pos, vec![f[0], f[2], f[4]]);
        pressure(&mut sims, pos, f[1], -1000.0);
        let outcome = run_ok(&mut sims, pos);
        assert!(outcome.messages[0].message().starts_with("Mesh: "));
        let model = model_of(&sims, pos);
        let case = sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string();
        let u = vectors(&sims, pos, &format!("{case}: Displacement"));
        let tip = mean_ux_at(&model, &u, 10.0);
        let exact = 1000.0 * 10.0 / E;
        assert!((tip - exact).abs() < 1e-3 * exact, "{tip} {exact}");
        let (xm, mid) = slab(&model, &u, 5.0);
        let expected = exact * xm / 10.0;
        assert!((mid - expected).abs() < 1e-3 * exact, "{mid} {expected}");
        let vm = scalar(&sims, pos, &format!("{case}: Von Mises"));
        for (n, v) in vm.iter().enumerate() {
            assert!((v - 1000.0).abs() < 5.0, "node {n}: {v}");
        }
        let sf = scalar(&sims, pos, &format!("{case}: Safety Factor"));
        assert!(sf.iter().all(|s| (s - 2.5e6 / 1000.0).abs() < 20.0));
        // The mesh fragment is a VTK XML grid of the elements.
        let db = sims.study_at_mut(pos).mesh_db_mut();
        let id = db.mesh_fragments()[0].id;
        let vtu = String::from_utf8(db.read_mesh_fragment_blob(id).unwrap()).unwrap();
        assert!(vtu.contains("<VTKFile type=\"UnstructuredGrid\""));
        assert!(vtu.contains(&format!("NumberOfCells=\"{}\"", model.mesh.tets.len())));
    }

    /// A bar fixed at x = 0 and pulled by a total force: the reactions sum to
    /// the force, the stress away from the fixed end is F/A, and a per-entity
    /// force on two faces applies the magnitude to each.
    #[test]
    fn fixed_bar_with_total_and_per_entity_forces() {
        let mut sims = Simulations::new();
        let (_, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
        let pos = static_study(&mut sims);
        set_absolute_size(&mut sims, pos, 0.5);
        fix(&mut sims, pos, vec![f[0]]);
        force(&mut sims, pos, vec![f[1]], [500.0, 0.0, 0.0], false);
        run_ok(&mut sims, pos);
        let case = sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string();
        let r = vectors(&sims, pos, &format!("{case}: Reaction Force"));
        let rx: f64 = r.iter().map(|v| v[0]).sum();
        assert!((rx + 500.0).abs() < 1e-3 * 500.0, "{rx}");
        let model = model_of(&sims, pos);
        let u = vectors(&sims, pos, &format!("{case}: Displacement"));
        let (x8, u8) = slab(&model, &u, 8.0);
        let (x4, u4) = slab(&model, &u, 4.0);
        let exact = 500.0 * (x8 - x4) / E;
        assert!(
            ((u8 - u4) - exact).abs() < 0.02 * exact,
            "{} {exact}",
            u8 - u4
        );

        // Per entity on the two end faces y-max and z-max (each 10 cm²):
        // each gets the full force, so the total reaction doubles.
        let mut sims = Simulations::new();
        let (_, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
        let pos = static_study(&mut sims);
        set_absolute_size(&mut sims, pos, 0.5);
        fix(&mut sims, pos, vec![f[0]]);
        force(&mut sims, pos, vec![f[3], f[5]], [100.0, 0.0, 0.0], true);
        run_ok(&mut sims, pos);
        let case = sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string();
        let r = vectors(&sims, pos, &format!("{case}: Reaction Force"));
        let rx: f64 = r.iter().map(|v| v[0]).sum();
        assert!((rx + 200.0).abs() < 1e-3 * 200.0, "{rx}");
    }

    /// Gravity on a cantilever: the vertical reactions carry the weight ρVg.
    #[test]
    fn gravity_reactions_carry_the_weight() {
        let mut sims = Simulations::new();
        let (_, f) = add_box(&mut sims, [0.0; 3], [4.0, 1.0, 2.0]);
        let pos = static_study(&mut sims);
        set_absolute_size(&mut sims, pos, 0.5);
        fix(&mut sims, pos, vec![f[0]]);
        let reg = sims.registry().clone();
        let loads = sims.study_at_mut(pos).load_cases_mut().items_mut()[0].loads_mut();
        let input = loads
            .create_gravity_load_input(Vector3::new(0.0, 0.0, -981.0))
            .unwrap();
        loads.add(Some(&input), &reg).unwrap();
        run_ok(&mut sims, pos);
        let case = sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string();
        let r = vectors(&sims, pos, &format!("{case}: Reaction Force"));
        let rz: f64 = r.iter().map(|v| v[2]).sum();
        let weight = 7.85e-3 * 8.0 * 981.0;
        assert!((rz - weight).abs() < 1e-3 * weight, "{rz} {weight}");
        // The free end sags.
        let u = vectors(&sims, pos, &format!("{case}: Displacement"));
        let model = model_of(&sims, pos);
        let tip = (0..model.node_count)
            .filter(|&n| model.mesh.nodes[n][0] == 4.0)
            .map(|n| u[n][2])
            .sum::<f64>();
        assert!(tip < 0.0);
    }

    /// Two half bars bonded across x = 5 behave as one bar.
    #[test]
    fn bonded_halves_act_as_one_bar() {
        let mut sims = Simulations::new();
        let (_, a) = add_box(&mut sims, [0.0; 3], [5.0, 1.0, 1.0]);
        let (_, b) = add_box(&mut sims, [5.0, 0.0, 0.0], [10.0, 1.0, 1.0]);
        let pos = static_study(&mut sims);
        set_absolute_size(&mut sims, pos, 0.5);
        frictionless(&mut sims, pos, vec![a[0], a[2], a[4], b[2], b[4]]);
        pressure(&mut sims, pos, b[1], -1000.0);
        let reg = sims.registry().clone();
        let contacts = sims.study_at_mut(pos).contacts_mut();
        let mut input = contacts.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![a[1]], &reg).unwrap();
        input.set_secondary_entities(vec![b[0]], &reg).unwrap();
        contacts.add(&input, &reg).unwrap();
        run_ok(&mut sims, pos);
        let model = model_of(&sims, pos);
        let case = sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string();
        let u = vectors(&sims, pos, &format!("{case}: Displacement"));
        let tip = mean_ux_at(&model, &u, 10.0);
        let exact = 1000.0 * 10.0 / E;
        assert!((tip - exact).abs() < 0.01 * exact, "{tip} {exact}");
    }

    /// A separation contact carries compression and lets go in tension.
    #[test]
    fn separation_contact_carries_compression_only() {
        let setup = |p: f64| {
            let mut sims = Simulations::new();
            let (_, a) = add_box(&mut sims, [0.0; 3], [5.0, 1.0, 1.0]);
            let (_, b) = add_box(&mut sims, [5.0, 0.0, 0.0], [10.0, 1.0, 1.0]);
            let pos = static_study(&mut sims);
            set_absolute_size(&mut sims, pos, 0.5);
            frictionless(&mut sims, pos, vec![a[0], a[2], a[4], b[2], b[4]]);
            pressure(&mut sims, pos, b[1], p);
            let reg = sims.registry().clone();
            let contacts = sims.study_at_mut(pos).contacts_mut();
            let mut input = contacts.create_separation_contact_input(false, None, None);
            input.set_primary_entities(vec![a[1]], &reg).unwrap();
            input.set_secondary_entities(vec![b[0]], &reg).unwrap();
            contacts.add(&input, &reg).unwrap();
            (sims, pos)
        };
        let (mut sims, pos) = setup(1000.0);
        run_ok(&mut sims, pos);
        let model = model_of(&sims, pos);
        let case = sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string();
        let u = vectors(&sims, pos, &format!("{case}: Displacement"));
        let tip = mean_ux_at(&model, &u, 10.0);
        let exact = -1000.0 * 10.0 / E;
        assert!((tip - exact).abs() < 0.01 * exact.abs(), "{tip} {exact}");
        // In tension the second half is released and nothing holds it along
        // x: the solve fails as unrestrained instead of transmitting tension.
        let (mut sims, pos) = setup(-1000.0);
        let outcome = run(&mut sims, pos, false);
        assert!(outcome.failed);
    }

    /// With rigid-body-mode removal on, a free bar pulled equally at both
    /// ends solves: the stretch is σL/E and the mean motion is zero.
    #[test]
    fn rigid_body_mode_removal_solves_a_free_balanced_bar() {
        let mut sims = Simulations::new();
        let (_, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
        let pos = static_study(&mut sims);
        set_absolute_size(&mut sims, pos, 0.5);
        pressure(&mut sims, pos, f[0], -1000.0);
        pressure(&mut sims, pos, f[1], -1000.0);
        let mut s = sims.study_at(pos).settings();
        s.general.set_remove_rigid_body_modes(true).unwrap();
        sims.study_at_mut(pos).commit_settings(&s).unwrap();
        run_ok(&mut sims, pos);
        let model = model_of(&sims, pos);
        let case = sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string();
        let u = vectors(&sims, pos, &format!("{case}: Displacement"));
        let stretch = mean_ux_at(&model, &u, 10.0) - mean_ux_at(&model, &u, 0.0);
        let exact = 1000.0 * 10.0 / E;
        assert!((stretch - exact).abs() < 0.01 * exact, "{stretch} {exact}");
        let mean: f64 = u.iter().map(|v| v[0]).sum::<f64>() / u.len() as f64;
        assert!(mean.abs() < 1e-3 * exact, "{mean}");
    }

    /// A remote support with all six components held at a far point acts
    /// like a rigid clamp of the face.
    #[test]
    fn remote_support_clamps_through_a_rigid_coupling() {
        let mut sims = Simulations::new();
        let (_, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
        let pos = static_study(&mut sims);
        set_absolute_size(&mut sims, pos, 0.5);
        let reg = sims.registry().clone();
        let cs = sims.study_at_mut(pos).load_cases_mut().items_mut()[0].constraints_mut();
        let input = cs.create_remote_constraint_input(
            vec![f[0]],
            Some(AxisMaskDefinition::create(true, true, true)),
            Some(AxisMaskDefinition::create(true, true, true)),
            Some(Vector3::new(-3.0, 0.5, 0.5)),
        );
        cs.add(Some(&input), &reg).expect("remote constraint");
        pressure(&mut sims, pos, f[1], -1000.0);
        run_ok(&mut sims, pos);
        let model = model_of(&sims, pos);
        let case = sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string();
        let u = vectors(&sims, pos, &format!("{case}: Displacement"));
        // The clamped face barely moves; the tip moves about σL/E.
        let root = mean_ux_at(&model, &u, 0.0);
        let tip = mean_ux_at(&model, &u, 10.0);
        let exact = 1000.0 * 10.0 / E;
        assert!(root.abs() < 0.01 * exact, "{root}");
        assert!((tip - exact).abs() < 0.05 * exact, "{tip} {exact}");
    }

    /// A bolt between two separate blocks carries the load across the gap:
    /// the far block moves by both blocks' stretch plus the bolt's.
    #[test]
    fn bolt_carries_load_across_a_gap_and_meets_its_preload() {
        let build = |preload: f64, pull: f64| {
            let mut sims = Simulations::new();
            let (ba, a) = add_box(&mut sims, [0.0; 3], [4.0, 1.0, 1.0]);
            let (_, b) = add_box(&mut sims, [5.0, 0.0, 0.0], [9.0, 1.0, 1.0]);
            let head = sims
                .registry_mut()
                .add_entity(ba, EntityKind::Edge)
                .unwrap();
            let ring = vec![
                [4.0, 0.0, 0.0],
                [4.0, 1.0, 0.0],
                [4.0, 1.0, 1.0],
                [4.0, 0.0, 1.0],
                [4.0, 0.0, 0.0],
            ];
            assert!(sims.registry_mut().set_edge_polyline(head, ring));
            let pos = static_study(&mut sims);
            set_absolute_size(&mut sims, pos, 0.5);
            fix(&mut sims, pos, vec![a[0]]);
            frictionless(&mut sims, pos, vec![b[2], b[4]]);
            if pull != 0.0 {
                force(&mut sims, pos, vec![b[1]], [pull, 0.0, 0.0], false);
            }
            let owner = sims.study_at(pos).connectors().unwrap().owner;
            let bolt = Connector {
                kind: ConnectorTypes::BoltConnectorType,
                name: "Bolt1".into(),
                suppressed: false,
                visible: true,
                deleted: false,
                entities: vec![head, b[0]],
                anchor_points: Vec::new(),
                dependent_entities: Vec::new(),
                rigid_sub_type: RigidConnectorTypes::UnknownRigidConnectorType,
                fixed_translations: AxisMaskDefinition::create(true, true, true),
                fixed_rotations: AxisMaskDefinition::create(true, true, true),
                bolt_head_location: Some(head),
                nut_or_thread_location: Some(b[0]),
                definition: None,
                preload: Some(crate::connectors::PreloadDefinition {
                    preload_type: BoltPreloadTypes::AxialBoltPreloadType,
                    preload_value: preload,
                    torque_coefficient: 0.0,
                }),
                material_name: None,
                custom_material: None,
                material_overridden: false,
            };
            let _ = owner;
            sims.study_at_mut(pos)
                .connectors_mut()
                .unwrap()
                .items
                .push(bolt);
            (sims, pos)
        };
        let (mut sims, pos) = build(0.0, 1000.0);
        run_ok(&mut sims, pos);
        let model = model_of(&sims, pos);
        let case = sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string();
        let u = vectors(&sims, pos, &format!("{case}: Displacement"));
        let far = mean_ux_at(&model, &u, 9.0);
        let near = mean_ux_at(&model, &u, 5.0);
        let a_end = mean_ux_at(&model, &u, 4.0);
        // The diameter is inferred from the head ring: twice its mean radius.
        assert!(
            far > near && near > a_end && a_end > 0.0,
            "{a_end} {near} {far}"
        );
        let block = 1000.0 * 4.0 / E;
        assert!(((far - near) - block).abs() < 0.1 * block, "{}", far - near);

        // With only a preload, nothing outside resists: the bolt can carry no
        // tension and the preload cannot be met.
        let (mut sims, pos) = build(500.0, 0.0);
        let outcome = run(&mut sims, pos, false);
        assert!(outcome.failed);
        assert!(
            outcome
                .messages
                .iter()
                .any(|m| m.message().contains("preload")),
            "{:?}",
            outcome
                .messages
                .iter()
                .map(|m| m.message().to_string())
                .collect::<Vec<_>>()
        );
    }

    /// A bolt from the far end ring of a bar to its near face, preloaded
    /// with P and nothing else, squeezes the bar by P·L/(E·A).
    #[test]
    fn bolt_preload_squeezes_the_clamped_bar() {
        let mut sims = Simulations::new();
        let (body, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
        let head = sims
            .registry_mut()
            .add_entity(body, EntityKind::Edge)
            .unwrap();
        let ring = vec![
            [10.0, 0.0, 0.0],
            [10.0, 1.0, 0.0],
            [10.0, 1.0, 1.0],
            [10.0, 0.0, 1.0],
            [10.0, 0.0, 0.0],
        ];
        assert!(sims.registry_mut().set_edge_polyline(head, ring));
        let pos = static_study(&mut sims);
        set_absolute_size(&mut sims, pos, 0.5);
        frictionless(&mut sims, pos, vec![f[0], f[2], f[4]]);
        let bolt = Connector {
            kind: ConnectorTypes::BoltConnectorType,
            name: "Bolt1".into(),
            suppressed: false,
            visible: true,
            deleted: false,
            entities: vec![head, f[0]],
            anchor_points: Vec::new(),
            dependent_entities: Vec::new(),
            rigid_sub_type: RigidConnectorTypes::UnknownRigidConnectorType,
            fixed_translations: AxisMaskDefinition::create(true, true, true),
            fixed_rotations: AxisMaskDefinition::create(true, true, true),
            bolt_head_location: Some(head),
            nut_or_thread_location: Some(f[0]),
            definition: None,
            preload: Some(crate::connectors::PreloadDefinition {
                preload_type: BoltPreloadTypes::AxialBoltPreloadType,
                preload_value: 500.0,
                torque_coefficient: 0.0,
            }),
            material_name: None,
            custom_material: None,
            material_overridden: false,
        };
        sims.study_at_mut(pos)
            .connectors_mut()
            .unwrap()
            .items
            .push(bolt);
        run_ok(&mut sims, pos);
        let model = model_of(&sims, pos);
        let case = sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string();
        let u = vectors(&sims, pos, &format!("{case}: Displacement"));
        let squeeze = mean_ux_at(&model, &u, 10.0) - mean_ux_at(&model, &u, 0.0);
        let exact = -500.0 * 10.0 / E;
        assert!(
            (squeeze - exact).abs() < 0.05 * exact.abs(),
            "{squeeze} {exact}"
        );
    }

    /// A study of `study_type` with its default case's loads suppressed.
    fn study_of(sims: &mut Simulations, study_type: StudyTypes) -> usize {
        Studies::model(0)
            .add(study_type, "", sims)
            .expect("add study");
        let pos = sims.studies.len() - 1;
        for l in &mut sims.study_at_mut(pos).load_cases_mut().items_mut()[0]
            .loads_mut()
            .items
        {
            l.suppressed = true;
        }
        pos
    }

    fn add_load(
        sims: &mut Simulations,
        pos: usize,
        make: impl Fn(&crate::loads::Loads) -> Option<crate::loads::LoadInput>,
    ) {
        let reg = sims.registry().clone();
        let loads = sims.study_at_mut(pos).load_cases_mut().items_mut()[0].loads_mut();
        let input = make(loads).expect("input");
        loads.add(Some(&input), &reg).expect("load");
    }

    fn case_name(sims: &Simulations, pos: usize) -> String {
        sims.study_at(pos).load_cases().items()[0]
            .name()
            .to_string()
    }

    /// Two end temperatures give a linear temperature along a bar.
    #[test]
    fn thermal_bar_between_two_temperatures() {
        let mut sims = Simulations::new();
        let (_, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
        let pos = study_of(&mut sims, StudyTypes::ThermalStudyType);
        set_absolute_size(&mut sims, pos, 0.5);
        add_load(&mut sims, pos, |l| {
            l.create_applied_temperature_load_input(vec![f[0]], 400.0)
        });
        add_load(&mut sims, pos, |l| {
            l.create_applied_temperature_load_input(vec![f[1]], 300.0)
        });
        run_ok(&mut sims, pos);
        let model = model_of(&sims, pos);
        let t = scalar(
            &sims,
            pos,
            &format!("{}: Temperature", case_name(&sims, pos)),
        );
        for n in 0..model.node_count {
            let exact = 400.0 - 10.0 * model.mesh.nodes[n][0];
            assert!((t[n] - exact).abs() < 1e-6, "{n}: {} {exact}", t[n]);
        }
    }

    /// A transient thermal study made by the workspace command and solved by
    /// the local-solve command: the API reports no type and refuses to
    /// solve it; the local solve reports each output time, the bar heats
    /// from its initial temperature towards the steady profile, and the last
    /// output long after the diffusion time is that profile.
    #[test]
    fn thermal_transient_study_solves_locally() {
        let mut sims = Simulations::new();
        let (_, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
        let study = Studies::model(0)
            .add_thermal_transient("", &mut sims)
            .expect("add study");
        assert_eq!(study.study_type(), StudyTypes::UnknownStudyType);
        assert_eq!(study.name(), "Study 1 - Transient Thermal");
        let pos = sims.studies.len() - 1;
        for l in &mut sims.study_at_mut(pos).load_cases_mut().items_mut()[0]
            .loads_mut()
            .items
        {
            l.suppressed = true;
        }
        set_absolute_size(&mut sims, pos, 0.5);
        add_load(&mut sims, pos, |l| {
            l.create_applied_temperature_load_input(vec![f[0]], 400.0)
        });
        add_load(&mut sims, pos, |l| {
            l.create_applied_temperature_load_input(vec![f[1]], 300.0)
        });
        // Steel: the diffusion time L²·ρ·c/k is about 2.6e3 s for 10 cm.
        {
            let t = sims
                .study_at_mut(pos)
                .thermal_transient_settings_mut()
                .unwrap();
            t.set_initial_temperature(300.0);
            t.set_output_interval_type(crate::transient::OutputIntervalType::TotalNumber);
            t.set_output_count(2);
            t.set_end_time(1.0e5);
        }
        assert!(Studies::model(0).solve(&mut sims, 0).is_err());
        let future = Studies::model(0).solve_locally(&mut sims, 0).unwrap();
        assert!(future.is_succeeded(), "{}", future.errors());
        assert_eq!(
            sims.study_at(pos).mesh_state(),
            crate::StudyMeshStates::UpToDateMeshState
        );
        let model = model_of(&sims, pos);
        let name = case_name(&sims, pos);
        let early = scalar(&sims, pos, &format!("{name} @ 50000 s: Temperature"));
        let late = scalar(&sims, pos, &format!("{name} @ 100000 s: Temperature"));
        for n in 0..model.node_count {
            let exact = 400.0 - 10.0 * model.mesh.nodes[n][0];
            assert!((late[n] - exact).abs() < 1e-3, "{n}: {} {exact}", late[n]);
            assert!(early[n] >= 300.0 - 1e-9 && early[n] <= 400.0 + 1e-9);
        }
    }

    /// Internal heat leaving by convection on every face: the convected heat
    /// equals the heat put in.
    #[test]
    fn thermal_internal_heat_balances_convection() {
        let mut sims = Simulations::new();
        let (body, f) = add_box(&mut sims, [0.0; 3], [4.0, 2.0, 1.0]);
        let pos = study_of(&mut sims, StudyTypes::ThermalStudyType);
        set_absolute_size(&mut sims, pos, 0.5);
        let q = 1.0e4;
        add_load(&mut sims, pos, |l| {
            l.create_thermal_internal_heat_load_input(vec![EntityRef::body(body)], q, false)
        });
        let (h, ambient) = (100.0, 300.0);
        add_load(&mut sims, pos, |l| {
            l.create_thermal_convection_load_input(f.to_vec(), h, ambient)
        });
        run_ok(&mut sims, pos);
        let model = model_of(&sims, pos);
        let t = scalar(
            &sims,
            pos,
            &format!("{}: Temperature", case_name(&sims, pos)),
        );
        // The convected heat ∫ h (T − T∞) dA over the boundary faces, with T
        // interpolated by each face's own shape functions.
        let tris = side_triangles(&model, &[EntityRef::body(body)]).unwrap();
        let out: f64 = side_faces(&model, &tris)
            .iter()
            .flat_map(|face| {
                fem::face_points(&model.mesh.nodes, &face.nodes)
                    .into_iter()
                    .map(|p| {
                        let tp: f64 = face.nodes.iter().zip(&p.n).map(|(&n, ni)| ni * t[n]).sum();
                        h * p.w * (tp - ambient)
                    })
                    .collect::<Vec<_>>()
            })
            .sum();
        assert!((out - q).abs() < 1e-6 * q, "{out} {q}");
        assert!(t.iter().all(|v| *v > ambient));
    }

    /// A bar heated uniformly by 100 K on symmetry supports expands freely
    /// by α·ΔT·L without stress.
    #[test]
    fn thermal_stress_free_expansion() {
        let mut sims = Simulations::new();
        let (body, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
        let pos = study_of(&mut sims, StudyTypes::ThermalStressStudyType);
        set_absolute_size(&mut sims, pos, 0.5);
        frictionless(&mut sims, pos, vec![f[0], f[2], f[4]]);
        add_load(&mut sims, pos, |l| {
            l.create_applied_temperature_load_input(
                vec![EntityRef::body(body)],
                REFERENCE_TEMPERATURE + 100.0,
            )
        });
        run_ok(&mut sims, pos);
        let model = model_of(&sims, pos);
        let case = case_name(&sims, pos);
        let u = vectors(&sims, pos, &format!("{case}: Displacement"));
        let alpha = crate::materials::DEFAULT_THERMAL_EXPANSION;
        let tip = mean_ux_at(&model, &u, 10.0);
        let exact = alpha * 100.0 * 10.0;
        assert!((tip - exact).abs() < 1e-3 * exact, "{tip} {exact}");
        let vm = scalar(&sims, pos, &format!("{case}: Von Mises"));
        let restrained = 2.0e9 * alpha * 100.0;
        assert!(
            vm.iter().all(|v| *v < 1e-3 * restrained),
            "{:?}",
            vm.iter().fold(0.0_f64, |m, v| m.max(*v))
        );
        let t = scalar(&sims, pos, &format!("{case}: Temperature"));
        assert!(
            t.iter()
                .all(|v| (v - REFERENCE_TEMPERATURE - 100.0).abs() < 1e-9)
        );
    }

    /// A modal study gives the mode-count number of ascending frequencies;
    /// a free body's first six are rigid (near 0 Hz), and fixing one end
    /// gives a first frequency that is positive and below the free body's
    /// first elastic one.
    #[test]
    fn modal_frequencies_and_rigid_modes() {
        let frequencies = |fixed: bool| {
            let mut sims = Simulations::new();
            let (_, f) = add_box(&mut sims, [0.0; 3], [6.0, 1.0, 1.0]);
            let pos = study_of(&mut sims, StudyTypes::ModalFrequenciesStudyType);
            set_absolute_size(&mut sims, pos, 0.5);
            if fixed {
                fix(&mut sims, pos, vec![f[0]]);
            }
            run_ok(&mut sims, pos);
            let case = case_name(&sims, pos);
            assert!(!vectors(&sims, pos, &format!("{case}: Mode 1")).is_empty());
            scalar(&sims, pos, &format!("{case}: Frequencies"))
        };
        let free = frequencies(false);
        assert_eq!(free.len(), 8);
        assert!(free.windows(2).all(|w| w[0] <= w[1]));
        let elastic = free[6];
        assert!(elastic > 0.0);
        assert!(free[..6].iter().all(|f| *f < 1e-3 * elastic), "{free:?}");
        let held = frequencies(true);
        assert!(held[0] > 0.0 && held[0] < elastic, "{held:?}");
    }

    /// A column fixed at its base and pressed at its top buckles at a
    /// positive load factor that halves when the load doubles.
    #[test]
    fn buckling_factor_is_inverse_to_the_load() {
        let factor = |p: f64| {
            let mut sims = Simulations::new();
            let (_, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
            let pos = study_of(&mut sims, StudyTypes::StructuralBucklingStudyType);
            set_absolute_size(&mut sims, pos, 0.5);
            fix(&mut sims, pos, vec![f[0]]);
            pressure(&mut sims, pos, f[1], p);
            run_ok(&mut sims, pos);
            let case = case_name(&sims, pos);
            assert!(!vectors(&sims, pos, &format!("{case}: Buckling Mode 1")).is_empty());
            scalar(&sims, pos, &format!("{case}: Load Factors"))
        };
        let one = factor(1000.0);
        let two = factor(2000.0);
        assert!(!one.is_empty() && one[0] > 0.0, "{one:?}");
        assert!(
            (two[0] - one[0] / 2.0).abs() < 1e-6 * one[0],
            "{one:?} {two:?}"
        );
        assert!(one.windows(2).all(|w| w[0] <= w[1]));
    }

    /// Every study type the local solver runs can be meshed on its own.
    #[test]
    fn every_locally_solved_type_meshes() {
        for study_type in [
            StudyTypes::LinearStaticStressStudyType,
            StudyTypes::ModalFrequenciesStudyType,
            StudyTypes::ThermalStudyType,
            StudyTypes::ThermalStressStudyType,
            StudyTypes::StructuralBucklingStudyType,
        ] {
            let mut sims = Simulations::new();
            add_box(&mut sims, [0.0; 3], [4.0, 1.0, 1.0]);
            let pos = study_of(&mut sims, study_type);
            set_absolute_size(&mut sims, pos, 0.5);
            let future = Studies::model(0)
                .generate_mesh(&mut sims, pos)
                .unwrap()
                .unwrap();
            assert!(future.is_succeeded(), "{study_type:?}: {}", future.errors());
            assert_eq!(
                sims.study_at(pos).mesh_state(),
                StudyMeshStates::UpToDateMeshState,
                "{study_type:?}"
            );
        }
    }

    /// The solve and mesh entry points run in process end to end.
    #[test]
    fn studies_solve_and_generate_mesh_run_in_process() {
        let mut sims = Simulations::new();
        let (_, f) = add_box(&mut sims, [0.0; 3], [10.0, 1.0, 1.0]);
        let pos = static_study(&mut sims);
        set_absolute_size(&mut sims, pos, 0.5);
        fix(&mut sims, pos, vec![f[0]]);
        pressure(&mut sims, pos, f[1], -1000.0);
        let future = Studies::model(0)
            .generate_mesh(&mut sims, 0)
            .unwrap()
            .unwrap();
        assert!(future.is_succeeded(), "{}", future.errors());
        assert_eq!(
            sims.study_at(pos).mesh_state(),
            StudyMeshStates::UpToDateMeshState
        );
        assert_eq!(sims.study_at(pos).mesh_db().mesh_fragments().len(), 1);
        assert!(sims.study_at(pos).mesh_db().fields().is_empty());

        let future = Studies::model(0).solve(&mut sims, 0).unwrap();
        assert!(future.is_succeeded(), "{}", future.errors());
        let study = sims.study_at(pos);
        assert_eq!(study.result_state(), StudyResultStates::UpToDateResultState);
        assert!(study.last_solve_time() > 0);
        let names: Vec<&str> = study
            .mesh_db()
            .fields()
            .iter()
            .map(|f| f.name.as_str())
            .collect();
        let case = study.load_cases().items()[0].name();
        for q in [
            "Displacement",
            "Stress",
            "Von Mises",
            "Safety Factor",
            "Reaction Force",
        ] {
            assert!(
                names.contains(&format!("{case}: {q}").as_str()),
                "{names:?}"
            );
        }
        let details = study.solve_details().unwrap();
        assert!(details.messages()[0].message().starts_with("Mesh: "));
    }

    /// A body without a material, an unusable size and an empty model fail
    /// with their reasons.
    #[test]
    fn model_failures() {
        let mut sims = Simulations::new();
        let pos = static_study(&mut sims);
        assert_eq!(
            build_model(sims.study_at(pos), sims.registry())
                .err()
                .as_deref(),
            Some("the study has no bodies to mesh")
        );
        let mut sims = Simulations::new();
        let (body, _) = add_box(&mut sims, [0.0; 3], [1.0; 3]);
        sims.registry_mut().design_materials.remove(&body);
        let pos = static_study(&mut sims);
        assert_eq!(
            build_model(sims.study_at(pos), sims.registry()).err(),
            Some(format!("body {body} has no material"))
        );
    }

    #[test]
    fn helpers() {
        let v = rotate_xyz([1.0, 0.0, 0.0], [0.0, 0.0, std::f64::consts::FRAC_PI_2]);
        assert!((v[1] - 1.0).abs() < 1e-12 && v[0].abs() < 1e-12);
        let v = rotate_xyz([1.0, 0.0, 0.0], [0.0, std::f64::consts::FRAC_PI_2, 0.0]);
        assert!((v[2] + 1.0).abs() < 1e-12);
        let w = barycentric(
            [0.25, 0.25, 0.0],
            [0.0; 3],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        );
        assert!((w[0] - 0.5).abs() < 1e-12 && (w[1] - 0.25).abs() < 1e-12);
        assert_eq!(
            solve3(
                [[2.0, 0.0, 0.0], [0.0, 4.0, 0.0], [0.0, 0.0, 8.0]],
                [2.0, 4.0, 8.0]
            ),
            Some([1.0; 3])
        );
        assert_eq!(solve3([[0.0; 3]; 3], [1.0; 3]), None);
        assert_eq!(
            solve_dense(vec![vec![2.0, 1.0], vec![1.0, 3.0]], vec![3.0, 4.0]),
            Some(vec![1.0, 1.0])
        );
        let d = distance_to_polyline([0.5, 1.0, 0.0], &[[0.0; 3], [1.0, 0.0, 0.0]]);
        assert!((d - 1.0).abs() < 1e-12);
    }
}
