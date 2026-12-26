//! The solve pre-check (§5.5): the setup rules a study must pass before the
//! local pipeline runs, evaluated on the study's own data.
//!
//! Each finding is a [`PrecheckMessage`] with a severity, a stable rule id and
//! a message in plain English. Errors block the solve, warnings do not; the
//! study state follows from the worst severity found (any error: not ready,
//! any warning: ready with warnings, otherwise ready).
//!
//! The structural study types run four passes, in this order:
//!
//! 1. **Bolts.** Every unsuppressed bolt needs exactly one head location and
//!    exactly one nut (with-nut bolts) or thread (threaded-hole bolts)
//!    location.
//! 2. **Loads and constraints, per load case.** Constraints claim the
//!    entities they act on (a face also claims its edges); a second
//!    constraint on an already claimed entity that fixes an axis the first one
//!    fixes is reported. Loads and point masses on claimed entities are
//!    reported as partly or wholly ignored. Constraints and loads on surface
//!    (sheet) bodies are counted and block the solve, because the solver
//!    drops surface bodies. Finally the load case must carry at least one load
//!    that acts on something the constraints leave free.
//! 3. **Degrees of freedom, per load case.** The bodies form groups (bonded
//!    by contacts, bolts and fully fixed rigid connectors), each group starts
//!    with six free rigid-body motions, and every constraint removes the
//!    motions it holds. Groups left fully or partly free are reported.
//! 4. **Bonded contacts that duplicate a connector** between the same bodies.
//!
//! Thermal stress adds the thermal-load pass and reports body groups no
//! thermal load reaches. A thermal study checks its thermal loads per load
//! case, blocks when a group of bodies has neither a thermal load nor a
//! contact to the rest, and needs a load that can take heat out (applied
//! temperature, convection or radiation). The electronics-cooling rules are
//! evaluated per study.

use std::collections::{BTreeMap, BTreeSet};

use crate::connectors::Connector;
use crate::constraints::Constraint;
use crate::enums::{
    BoltConnectorSubTypes, BoltPreloadTypes, ConnectorTypes, ConstraintTypes, ContactTypes,
    HealthStatuses, LoadTypes, PrecheckMessageSeverities, PrecheckStates, StudyTypes,
};
use crate::loadcase::{LoadCase, supports_multiple_load_cases};
use crate::loads::Load;
use crate::reference::{EdgeCurve, EntityKind, EntityRef, EntityRegistry, FaceSurface};
use crate::settings::supports_remove_rigid_body_modes;
use crate::study::{PrecheckMessage, Study, supports_point_masses};

/// Runs the pre-check of `study` against the entities of `registry` and
/// returns the resulting state with the messages in evaluation order.
pub(crate) fn run_study_precheck(
    study: &Study,
    registry: &EntityRegistry,
) -> (PrecheckStates, Vec<PrecheckMessage>) {
    let mut out = Messages::default();
    match study.setup_type() {
        StudyTypes::LinearStaticStressStudyType | StudyTypes::StructuralBucklingStudyType => {
            refinement_rule(study, &mut out);
            run_structural(study, registry, Variant::Static, &mut out);
        }
        StudyTypes::ModalFrequenciesStudyType => {
            run_structural(study, registry, Variant::Modal, &mut out);
        }
        StudyTypes::ThermalStressStudyType => {
            run_structural(study, registry, Variant::ThermalStress, &mut out);
        }
        StudyTypes::ThermalStudyType => run_thermal(study, registry, &mut out),
        StudyTypes::ElectronicsCoolingStudyType => run_electronics_cooling(study, &mut out),
        // Injection moulding needs melt, viscosity and runner data the port
        // does not model; unknown and generative studies have no local setup
        // rules.
        StudyTypes::InjectionMoldingStudyType
        | StudyTypes::UnknownStudyType
        | StudyTypes::GenerativeStudyType => {}
    }
    let messages = out.0;
    let state = if messages
        .iter()
        .any(|m| m.severity() == PrecheckMessageSeverities::ErrorPrecheckMessageSeverity)
    {
        PrecheckStates::NotReadyToSolvePrecheckState
    } else if messages
        .iter()
        .any(|m| m.severity() == PrecheckMessageSeverities::WarningPrecheckMessageSeverity)
    {
        PrecheckStates::ReadyToSolveWithWarningsPrecheckState
    } else {
        PrecheckStates::ReadyToSolvePrecheckState
    };
    (state, messages)
}

// -- messages ---------------------------------------------------------------------------

/// The collected messages.
#[derive(Default)]
struct Messages(Vec<PrecheckMessage>);

impl Messages {
    fn error(&mut self, rule: &'static str, text: String) {
        self.0.push(PrecheckMessage::for_rule(
            PrecheckMessageSeverities::ErrorPrecheckMessageSeverity,
            rule,
            text,
        ));
    }

    fn warning(&mut self, rule: &'static str, text: String) {
        self.0.push(PrecheckMessage::for_rule(
            PrecheckMessageSeverities::WarningPrecheckMessageSeverity,
            rule,
            text,
        ));
    }
}

/// The rule ids, one per rule.
pub mod rules {
    /// A transient thermal general setting outside its limits.
    pub const TRANSIENT_SETTING_RANGE: &str = "transient-setting-range";
    /// More than one load case with adaptive mesh refinement on.
    pub const REFINEMENT_WITH_LOAD_CASES: &str = "refinement-with-several-load-cases";
    /// A bolt without exactly one head location.
    pub const BOLT_HEAD: &str = "bolt-head-location";
    /// A with-nut bolt without exactly one nut location.
    pub const BOLT_NUT: &str = "bolt-nut-location";
    /// A threaded-hole bolt without exactly one thread location.
    pub const BOLT_THREADS: &str = "bolt-thread-location";
    /// A constraint fixes an axis another constraint on the same entity fixes.
    pub const DUPLICATE_CONSTRAINT: &str = "duplicate-constraint-direction";
    /// Constraints on surface bodies.
    pub const CONSTRAINTS_ON_SURFACES: &str = "constraints-on-surface-bodies";
    /// A load whose targets are all gone.
    pub const INVALID_LOAD: &str = "invalid-load";
    /// A load that lost some of its targets.
    pub const LOAD_LOST_TARGETS: &str = "load-lost-targets";
    /// A load on an entity a constraint holds in some directions.
    pub const LOAD_PARTLY_CONSTRAINED: &str = "load-on-partly-constrained-entity";
    /// A load on an entity a constraint holds completely.
    pub const LOAD_FULLY_CONSTRAINED: &str = "load-on-fully-constrained-entity";
    /// Hydrostatic pressure without gravity.
    pub const HYDROSTATIC_WITHOUT_GRAVITY: &str = "hydrostatic-without-gravity";
    /// A point mass whose targets are all gone.
    pub const INVALID_POINT_MASS: &str = "invalid-point-mass";
    /// A point mass that lost some of its targets.
    pub const POINT_MASS_LOST_TARGETS: &str = "point-mass-lost-targets";
    /// Point masses but neither gravity nor any other load.
    pub const NO_LOADS_WITH_POINT_MASS: &str = "no-loads-with-point-mass";
    /// Point masses without gravity.
    pub const POINT_MASS_WITHOUT_GRAVITY: &str = "point-mass-without-gravity";
    /// A point mass on an entity a constraint holds in some directions.
    pub const POINT_MASS_PARTLY_CONSTRAINED: &str = "point-mass-on-partly-constrained-entity";
    /// A point mass on an entity a constraint holds completely.
    pub const POINT_MASS_FULLY_CONSTRAINED: &str = "point-mass-on-fully-constrained-entity";
    /// Loads on surface bodies.
    pub const LOADS_ON_SURFACES: &str = "loads-on-surface-bodies";
    /// No structural load at all.
    pub const NO_STRUCTURAL_LOAD: &str = "no-structural-load";
    /// No structural load besides gravity.
    pub const NO_LOAD_BESIDES_GRAVITY: &str = "no-structural-load-besides-gravity";
    /// Every load acts on fully fixed entities.
    pub const LOADS_ON_FIXED: &str = "loads-only-on-fixed-entities";
    /// A modal study with loads while preloaded modes are off.
    pub const MODAL_LOADS_IGNORED: &str = "modal-loads-ignored";
    /// A modal study with preloaded modes on and no structural load.
    pub const MODAL_NO_LOAD: &str = "modal-preload-without-loads";
    /// No group of bodies is held by any constraint.
    pub const NO_CONSTRAINT: &str = "no-structural-constraint";
    /// The hint that rigid-body-mode removal could replace constraints.
    pub const RIGID_BODY_MODES_HINT: &str = "rigid-body-modes-hint";
    /// Every group is at least partly free.
    pub const NOT_ENOUGH_CONSTRAINTS: &str = "not-enough-constraints";
    /// Some groups are not held at all.
    pub const FREE_GROUPS: &str = "fully-unconstrained-groups";
    /// Some groups are held in some directions only.
    pub const PARTLY_FREE_GROUPS: &str = "partially-constrained-groups";
    /// Some groups may still move.
    pub const MAYBE_FREE_GROUPS: &str = "potentially-unconstrained-groups";
    /// A bonded contact duplicates a connector between the same bodies.
    pub const CONTACT_DUPLICATES_CONNECTOR: &str = "contact-duplicates-connector";
    /// A load case without a thermal load.
    pub const NO_THERMAL_LOAD: &str = "no-thermal-load";
    /// Body groups no thermal load reaches.
    pub const THERMALLY_FREE_GROUPS: &str = "groups-without-thermal-load";
    /// A thermal load case with no load that can take heat out.
    pub const NO_HEAT_SINK: &str = "no-heat-sink";
    /// An internal heat load with a power that is not positive.
    pub const HEAT_POWER_NOT_POSITIVE: &str = "heat-power-not-positive";
    /// An electronics-cooling study without an internal heat load.
    pub const NO_HEAT_SOURCE: &str = "no-internal-heat-load";
    /// A body with a heat load and a fan or heat sink.
    pub const HEAT_WITH_FAN_OR_SINK: &str = "heat-load-with-fan-or-sink";
    /// A body with more than one fan.
    pub const SEVERAL_FANS: &str = "several-fans-on-body";
    /// A body with more than one heat sink.
    pub const SEVERAL_SINKS: &str = "several-heat-sinks-on-body";
    /// A body with more than one heat load.
    pub const SEVERAL_HEAT_LOADS: &str = "several-heat-loads-on-body";
}

/// The text that names the load case, empty on study types with one load case.
fn case_suffix(study: &Study, lc: &LoadCase) -> String {
    if supports_multiple_load_cases(study.setup_type()) {
        format!(" in load case \"{}\"", lc.name())
    } else {
        String::new()
    }
}

// -- adaptive refinement ---------------------------------------------------------------

/// Adaptive refinement refines against one load case: with refinement on and
/// more than one unsuppressed load case the study cannot be solved.
fn refinement_rule(study: &Study, out: &mut Messages) {
    if !supports_multiple_load_cases(study.setup_type()) {
        return;
    }
    let active_cases = study
        .load_cases()
        .items()
        .iter()
        .filter(|lc| lc.is_valid() && !lc.is_suppressed())
        .count();
    if active_cases > 1 && study.settings().adaptive.maximum_number_of_refinements() > 0 {
        out.error(
            rules::REFINEMENT_WITH_LOAD_CASES,
            "Adaptive mesh refinement works on a single load case. Suppress all load cases \
             but one, or turn refinement off."
                .to_owned(),
        );
    }
}

// -- the structural passes -------------------------------------------------------------

/// The structural study families, which differ in their load options and in
/// how severe an unrestrained model is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Variant {
    /// Static stress and buckling.
    Static,
    /// Modal frequencies: free bodies are legal (they give rigid-body modes).
    Modal,
    /// Thermal stress: the temperature field is the load.
    ThermalStress,
}

fn run_structural(study: &Study, registry: &EntityRegistry, variant: Variant, out: &mut Messages) {
    validate_bolts(study, out);
    let cases: Vec<&LoadCase> = study
        .load_cases()
        .items()
        .iter()
        .filter(|lc| lc.is_valid() && !lc.is_suppressed())
        .collect();
    let bolt_preload = has_bolt_preload(study, registry);
    for lc in &cases {
        validate_loads(study, lc, registry, variant, bolt_preload, out);
    }
    if variant == Variant::ThermalStress {
        for lc in &cases {
            validate_thermal_loads(study, lc, registry, out);
        }
    }
    let groups = BodyGroups::build(study, registry, true);
    let thermal_groups = BodyGroups::build(study, registry, false);
    for lc in &cases {
        validate_dof(study, lc, registry, &groups, variant, out);
        if variant == Variant::ThermalStress {
            let free = thermally_free_groups(lc, registry, &thermal_groups);
            if free > 0 {
                out.warning(
                    rules::THERMALLY_FREE_GROUPS,
                    format!(
                        "{free} group(s) of bodies carry no thermal load{}.",
                        case_suffix(study, lc)
                    ),
                );
            }
        }
    }
    validate_contact_connector_conflicts(study, registry, out);
}

/// The thermal study: thermal loads per load case, body groups without any
/// thermal load, bonded contacts beside connectors, and a way for heat to
/// leave the model.
fn run_thermal(study: &Study, registry: &EntityRegistry, out: &mut Messages) {
    // A transient thermal study's general settings must be within their
    // limits (the settings report an unhealthy status otherwise).
    if let Some(settings) = study.thermal_transient_settings() {
        for name in settings.out_of_range() {
            out.error(
                rules::TRANSIENT_SETTING_RANGE,
                format!("The transient setting {name} is outside its limits."),
            );
        }
    }
    let cases: Vec<&LoadCase> = study
        .load_cases()
        .items()
        .iter()
        .filter(|lc| lc.is_valid() && !lc.is_suppressed())
        .collect();
    for lc in &cases {
        validate_thermal_loads(study, lc, registry, out);
    }
    let groups = BodyGroups::build(study, registry, false);
    for lc in &cases {
        let free = thermally_free_groups(lc, registry, &groups);
        if groups.count >= 2 && free >= 1 {
            out.error(
                rules::THERMALLY_FREE_GROUPS,
                format!(
                    "{free} group(s) of bodies carry no thermal load and touch no other body{}. \
                     Add a thermal load or a contact.",
                    case_suffix(study, lc)
                ),
            );
        }
    }
    validate_contact_connector_conflicts(study, registry, out);
    for lc in &cases {
        if lc.health_status(registry) != Ok(HealthStatuses::UpToDateHealthStatus) {
            continue;
        }
        let has_sink = lc.loads().items().iter().any(|l| {
            l.is_valid()
                && is_thermal_load(l.kind())
                && !is_heat_source(l.kind())
                && l.health_status(registry) == HealthStatuses::UpToDateHealthStatus
        });
        if !has_sink {
            out.error(
                rules::NO_HEAT_SINK,
                format!(
                    "Heat has no way to leave the model in load case \"{}\". Add an applied \
                     temperature, a convection or a radiation load.",
                    lc.name()
                ),
            );
        }
    }
}

/// Whether the load kind is a thermal load.
const fn is_thermal_load(kind: LoadTypes) -> bool {
    matches!(
        kind,
        LoadTypes::AppliedTemperatureLoadType
            | LoadTypes::ThermalConvectionLoadType
            | LoadTypes::RadiationLoadType
            | LoadTypes::ThermalInternalHeatLoadType
            | LoadTypes::ThermalSurfaceHeatLoadType
    )
}

/// Whether the thermal load only adds heat (it cannot take heat out).
const fn is_heat_source(kind: LoadTypes) -> bool {
    matches!(
        kind,
        LoadTypes::ThermalInternalHeatLoadType | LoadTypes::ThermalSurfaceHeatLoadType
    )
}

/// The thermal loads of one load case: lost targets are reported, and the
/// load case needs at least one thermal load.
fn validate_thermal_loads(
    study: &Study,
    lc: &LoadCase,
    registry: &EntityRegistry,
    out: &mut Messages,
) {
    let suffix = case_suffix(study, lc);
    let mut has_thermal_load = false;
    for l in lc.loads().items() {
        if !l.is_valid() || l.is_suppressed() || !is_thermal_load(l.kind()) {
            continue;
        }
        match l.health_status(registry) {
            HealthStatuses::InvalidHealthStatus => out.warning(
                rules::INVALID_LOAD,
                format!(
                    "Load \"{}\"{suffix} has no target left and is ignored.",
                    l.name()
                ),
            ),
            HealthStatuses::LostReferenceHealthStatus => {
                out.warning(
                    rules::LOAD_LOST_TARGETS,
                    format!("Load \"{}\"{suffix} lost some of its targets.", l.name()),
                );
                has_thermal_load = true;
            }
            HealthStatuses::UpToDateHealthStatus => has_thermal_load = true,
            _ => {}
        }
    }
    if !has_thermal_load {
        out.error(
            rules::NO_THERMAL_LOAD,
            format!("There is no thermal load{suffix}."),
        );
    }
}

/// The number of body groups no healthy thermal load of the load case
/// reaches.
fn thermally_free_groups(lc: &LoadCase, registry: &EntityRegistry, groups: &BodyGroups) -> usize {
    let mut reached = vec![false; groups.count];
    for l in lc.loads().items() {
        if !l.is_valid()
            || l.is_suppressed()
            || !is_thermal_load(l.kind())
            || !matches!(
                l.health_status(registry),
                HealthStatuses::UpToDateHealthStatus | HealthStatuses::LostReferenceHealthStatus
            )
        {
            continue;
        }
        for r in l.entities().iter().filter(|r| registry.contains(r)) {
            if let Some(&g) = groups.group_of.get(&r.body) {
                reached[g] = true;
            }
        }
    }
    reached.iter().filter(|&&r| !r).count()
}

/// The live, unsuppressed connectors of the study.
fn live_connectors(study: &Study) -> impl Iterator<Item = &Connector> {
    study
        .connectors()
        .into_iter()
        .flat_map(|c| c.items().iter())
        .filter(|c| !c.is_suppressed())
}

/// Pass 1: the bolt locations.
fn validate_bolts(study: &Study, out: &mut Messages) {
    for bolt in live_connectors(study) {
        if bolt.connector_type() != ConnectorTypes::BoltConnectorType {
            continue;
        }
        let name = bolt.name();
        if bolt.bolt_head_location().is_none() {
            out.error(
                rules::BOLT_HEAD,
                format!("Bolt \"{name}\" needs one edge as its head location."),
            );
        }
        let with_nut = bolt
            .definition()
            .is_some_and(|d| d.sub_type() == BoltConnectorSubTypes::BoltWithNutSubType);
        if bolt.nut_or_thread_location().is_none() {
            if with_nut {
                out.error(
                    rules::BOLT_NUT,
                    format!("Bolt \"{name}\" needs one edge or face as its nut location."),
                );
            } else {
                out.error(
                    rules::BOLT_THREADS,
                    format!("Bolt \"{name}\" needs one face as its thread location."),
                );
            }
        }
    }
}

/// Whether some bolt carries an axial preload: a preload is a load of its own.
fn has_bolt_preload(study: &Study, registry: &EntityRegistry) -> bool {
    live_connectors(study).any(|c| {
        c.connector_type() == ConnectorTypes::BoltConnectorType
            && c.bolt_head_location()
                .is_some_and(|h| registry.contains(&h))
            && c.preload().is_some_and(|p| {
                p.preload_type() != BoltPreloadTypes::TorqueBoltPreloadType
                    && p.preload_value() > 0.0
            })
    })
}

/// Whether the entity lies on a solid (not a surface) body.
fn on_solid(registry: &EntityRegistry, r: &EntityRef) -> bool {
    !registry.is_sheet_body(r.body)
}

/// Whether every alive entity of the constraint lies on a solid body.
fn constraint_on_solid(c: &Constraint, registry: &EntityRegistry) -> bool {
    c.entities()
        .iter()
        .filter(|r| registry.contains(r))
        .all(|r| on_solid(registry, r))
}

/// Whether the constraint holds its entities completely: all three
/// translations, and on surface bodies and for remote constraints all three
/// rotations as well. A frictionless constraint never holds completely; a pin
/// holds completely when it fixes all three of its cylindrical axes.
fn is_fully_fixed(c: &Constraint, registry: &EntityRegistry) -> bool {
    let t = c.constrained_translations();
    let r = c.constrained_rotations();
    if c.kind() == ConstraintTypes::FrictionlessConstraintType || !(t.x && t.y && t.z) {
        return false;
    }
    let all_rotations = r.x && r.y && r.z;
    if c.kind() != ConstraintTypes::PinConstraintType
        && !constraint_on_solid(c, registry)
        && !all_rotations
    {
        return false;
    }
    if c.kind() == ConstraintTypes::RemoteConstraintType {
        return all_rotations;
    }
    true
}

/// Whether a prescribed displacement moves the model along a fixed axis: a
/// nonzero prescribed displacement is a load of its own.
fn prescribes_motion(c: &Constraint) -> bool {
    if c.kind() != ConstraintTypes::PrescribedDisplacementConstraintType {
        return false;
    }
    let t = c.constrained_translations();
    let d = c.displacement();
    (t.x && d.x != 0.0) || (t.y && d.y != 0.0) || (t.z && d.z != 0.0)
}

/// The six axis bits of a constraint: translations x, y, z, then rotations.
fn axis_bits(c: &Constraint) -> [bool; 6] {
    let t = c.constrained_translations();
    let r = c.constrained_rotations();
    [t.x, t.y, t.z, r.x, r.y, r.z]
}

/// Whether the load kind is a structural or body load the load pass checks.
const fn is_structural_or_body_load(kind: LoadTypes) -> bool {
    matches!(
        kind,
        LoadTypes::PressureLoadType
            | LoadTypes::HydrostaticPressureLoadType
            | LoadTypes::ForceLoadType
            | LoadTypes::MomentLoadType
            | LoadTypes::BearingLoadType
            | LoadTypes::GravityLoadType
            | LoadTypes::LinearGlobalLoadType
            | LoadTypes::AngularGlobalLoadType
    )
}

/// Whether the load acts on the whole model along a direction (global
/// accelerations): it always loads the free parts.
const fn is_directional_body_load(kind: LoadTypes) -> bool {
    matches!(
        kind,
        LoadTypes::LinearGlobalLoadType | LoadTypes::AngularGlobalLoadType
    )
}

/// The constraint that claimed each entity first, by index into the load
/// case's healthy constraints. A face also claims its edges.
struct Claims<'a> {
    by_entity: BTreeMap<EntityRef, &'a Constraint>,
}

impl<'a> Claims<'a> {
    /// Claims `r` (and, for a face, its edges) for `c`; returns whether `r`
    /// itself was still free.
    fn claim(&mut self, r: EntityRef, c: &'a Constraint, registry: &EntityRegistry) -> bool {
        let fresh = !self.by_entity.contains_key(&r);
        self.by_entity.entry(r).or_insert(c);
        if r.kind == EntityKind::Face {
            for edge in registry.edges_of_face(r) {
                self.by_entity.entry(edge).or_insert(c);
            }
        }
        fresh
    }

    fn get(&self, r: &EntityRef) -> Option<&'a Constraint> {
        self.by_entity.get(r).copied()
    }
}

/// Pass 2: the loads and constraints of one load case.
fn validate_loads(
    study: &Study,
    lc: &LoadCase,
    registry: &EntityRegistry,
    variant: Variant,
    bolt_preload: bool,
    out: &mut Messages,
) {
    // The load options: whether missing loads are checked at all, whether
    // gravity counts as a load, whether point masses need gravity, whether a
    // structural load is required.
    let (check_missing, gravity_counts, point_mass_needs_gravity, require_load) = match variant {
        Variant::Static => (true, true, true, true),
        // The port does not model preloaded modes; they are off.
        Variant::Modal => (false, true, false, true),
        Variant::ThermalStress => (true, true, true, false),
    };
    let suffix = case_suffix(study, lc);

    // Constraints.
    let constraints: Vec<&Constraint> = lc
        .constraints()
        .items()
        .iter()
        .filter(|c| {
            c.is_valid()
                && !c.is_suppressed()
                && c.health_status(registry) == HealthStatuses::UpToDateHealthStatus
        })
        .collect();
    let mut claims = Claims {
        by_entity: BTreeMap::new(),
    };
    let mut prescribed = false;
    let mut constraint_refs = 0usize;
    let mut surface_constraints = 0usize;
    for &c in &constraints {
        prescribed |= prescribes_motion(c);
        let mut counted_surface = false;
        for r in c.entities().iter().filter(|r| registry.contains(r)) {
            if !counted_surface && !on_solid(registry, r) {
                surface_constraints += 1;
                counted_surface = true;
            }
            constraint_refs += 1;
            if claims.claim(*r, c, registry) {
                continue;
            }
            // Already claimed: compare with every other constraint on this
            // exact entity; a shared fixed axis is reported once per entity.
            let mine = axis_bits(c);
            let overlap = constraints.iter().any(|&other| {
                !std::ptr::eq(other, c)
                    && other.entities().contains(r)
                    && axis_bits(other)
                        .iter()
                        .zip(mine.iter())
                        .take(3)
                        .any(|(a, b)| *a && *b)
            });
            if overlap {
                out.warning(
                    rules::DUPLICATE_CONSTRAINT,
                    format!(
                        "Constraint \"{}\" acts on an entity another constraint already \
                         holds in the same direction.",
                        c.name()
                    ),
                );
            }
        }
    }
    if surface_constraints > 0 {
        out.error(
            rules::CONSTRAINTS_ON_SURFACES,
            format!(
                "{surface_constraints} constraint(s) act on surface bodies, which the solve \
                 leaves out. Delete these constraints or turn the surface bodies into solids."
            ),
        );
    }

    // Loads: first the surface-body count and the gravity flag.
    let loads: Vec<&Load> = lc
        .loads()
        .items()
        .iter()
        .filter(|l| l.is_valid() && !l.is_suppressed() && is_structural_or_body_load(l.kind()))
        .collect();
    let mut surface_loads = 0usize;
    let mut has_gravity = false;
    for l in &loads {
        if l.entities()
            .iter()
            .any(|r| registry.contains(r) && !on_solid(registry, r))
        {
            surface_loads += 1;
        }
        if l.kind() == LoadTypes::GravityLoadType {
            has_gravity = true;
        }
    }
    // Then each load against the constraints.
    let mut has_hydrostatic = false;
    let mut any_non_gravity = false;
    let mut effective = false;
    for l in &loads {
        if l.kind() == LoadTypes::HydrostaticPressureLoadType {
            has_hydrostatic = true;
        }
        match l.health_status(registry) {
            HealthStatuses::InvalidHealthStatus => {
                out.warning(
                    rules::INVALID_LOAD,
                    format!(
                        "Load \"{}\"{suffix} has no target left and is ignored.",
                        l.name()
                    ),
                );
                continue;
            }
            HealthStatuses::LostReferenceHealthStatus => {
                out.warning(
                    rules::LOAD_LOST_TARGETS,
                    format!(
                        "Load \"{}\"{suffix} lost some of its targets and is ignored.",
                        l.name()
                    ),
                );
                continue;
            }
            HealthStatuses::UpToDateHealthStatus => {}
            _ => continue,
        }
        if l.kind() == LoadTypes::GravityLoadType {
            has_gravity = true;
            effective |= gravity_counts;
            continue;
        }
        any_non_gravity = true;
        if is_directional_body_load(l.kind()) {
            effective = true;
            continue;
        }
        for r in l.entities().iter().filter(|r| registry.contains(r)) {
            match claims.get(r) {
                None => effective = true,
                Some(c) => {
                    if is_fully_fixed(c, registry) {
                        out.warning(
                            rules::LOAD_FULLY_CONSTRAINED,
                            format!(
                                "Load \"{}\" and constraint \"{}\" act on the same \
                                 entity{suffix}. The entity is fully fixed, so the load \
                                 is ignored.",
                                l.name(),
                                c.name()
                            ),
                        );
                    } else {
                        effective = true;
                        out.warning(
                            rules::LOAD_PARTLY_CONSTRAINED,
                            format!(
                                "Load \"{}\" and constraint \"{}\" act on the same \
                                 entity{suffix}. The load is ignored in the fixed \
                                 directions.",
                                l.name(),
                                c.name()
                            ),
                        );
                    }
                }
            }
        }
    }
    if has_hydrostatic && !has_gravity {
        out.error(
            rules::HYDROSTATIC_WITHOUT_GRAVITY,
            format!("Hydrostatic pressure needs gravity{suffix}. Turn the gravity load on."),
        );
    }
    let mut no_gravity_flag = !has_gravity && point_mass_needs_gravity;

    // Point masses.
    if supports_point_masses(study.setup_type()) {
        let masses = study
            .point_masses()
            .into_iter()
            .flat_map(|p| p.items().iter())
            .filter(|p| p.is_valid() && !p.is_suppressed());
        for pm in masses {
            let name = pm.name().unwrap_or_default();
            match pm.health_status(registry) {
                HealthStatuses::InvalidHealthStatus => {
                    out.warning(
                        rules::INVALID_POINT_MASS,
                        format!("Point mass \"{name}\"{suffix} has no target left and is ignored."),
                    );
                    continue;
                }
                HealthStatuses::LostReferenceHealthStatus => {
                    out.warning(
                        rules::POINT_MASS_LOST_TARGETS,
                        format!("Point mass \"{name}\"{suffix} lost some of its targets."),
                    );
                }
                HealthStatuses::UpToDateHealthStatus => {}
                _ => continue,
            }
            if no_gravity_flag {
                if any_non_gravity {
                    out.warning(
                        rules::POINT_MASS_WITHOUT_GRAVITY,
                        format!(
                            "Gravity is off{suffix}. Point masses only act through gravity, \
                             so they are ignored."
                        ),
                    );
                } else {
                    out.error(
                        rules::NO_LOADS_WITH_POINT_MASS,
                        format!(
                            "There are no loads{suffix}. Add a structural or global load; \
                             point masses only act when gravity is on."
                        ),
                    );
                }
                no_gravity_flag = false;
            }
            for r in pm.entities().iter().filter(|r| registry.contains(r)) {
                match claims.get(r) {
                    None => effective = true,
                    Some(c) => {
                        if is_fully_fixed(c, registry) {
                            out.warning(
                                rules::POINT_MASS_FULLY_CONSTRAINED,
                                format!(
                                    "Point mass \"{name}\" and constraint \"{}\" share a \
                                     target. The target is fully fixed, so the point mass is \
                                     ignored.",
                                    c.name()
                                ),
                            );
                        } else {
                            out.warning(
                                rules::POINT_MASS_PARTLY_CONSTRAINED,
                                format!(
                                    "Point mass \"{name}\" and constraint \"{}\" share a \
                                     target. The point mass is ignored in the fixed \
                                     directions.",
                                    c.name()
                                ),
                            );
                        }
                    }
                }
            }
        }
    }

    // The load case as a whole.
    if surface_loads > 0 {
        out.error(
            rules::LOADS_ON_SURFACES,
            format!(
                "{surface_loads} load(s) act on surface bodies, which the solve leaves out. \
                 Delete these loads or turn the surface bodies into solids."
            ),
        );
        return;
    }
    if !check_missing {
        if variant == Variant::Modal && effective {
            out.warning(
                rules::MODAL_LOADS_IGNORED,
                format!(
                    "The loads{suffix} do not affect the mode shapes unless preloaded modes \
                     are computed."
                ),
            );
        }
        return;
    }
    if bolt_preload || effective || !require_load {
        return;
    }
    let prescribed_counts = prescribed && constraint_refs > 1;
    if !any_non_gravity {
        if prescribed_counts {
            return;
        }
        if !gravity_counts && no_gravity_flag {
            out.error(
                rules::NO_LOAD_BESIDES_GRAVITY,
                format!("There is no structural load besides gravity{suffix}."),
            );
        } else {
            out.error(
                rules::NO_STRUCTURAL_LOAD,
                format!("There is no structural load{suffix}."),
            );
        }
    } else if prescribed_counts {
        out.warning(
            rules::LOADS_ON_FIXED,
            format!("Every load{suffix} acts on fully fixed entities."),
        );
    } else {
        out.error(
            rules::LOADS_ON_FIXED,
            format!("Every load{suffix} acts on fully fixed entities, so nothing is loaded."),
        );
    }
}

// -- degrees of freedom -----------------------------------------------------------------

/// The bodies of the study's model grouped by what bonds them: contacts,
/// bolts and fully fixed rigid connectors. Line contacts on solid bodies and
/// flexible connectors leave the bodies apart. For heat flow (`structural`
/// false) every non-free contact joins its bodies and connectors are left out.
struct BodyGroups {
    /// Body id to group index.
    group_of: BTreeMap<u32, usize>,
    /// The number of groups.
    count: usize,
}

impl BodyGroups {
    fn build(study: &Study, registry: &EntityRegistry, structural: bool) -> Self {
        let bodies: Vec<u32> = registry
            .bodies()
            .filter(|b| registry.model_of(*b) == Some(study.model()))
            .collect();
        let mut parent: Vec<usize> = (0..bodies.len()).collect();
        let index: BTreeMap<u32, usize> = bodies.iter().enumerate().map(|(i, b)| (*b, i)).collect();
        fn find(parent: &mut [usize], mut i: usize) -> usize {
            while parent[i] != i {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            i
        }
        let mut union = |a: u32, b: u32| {
            if let (Some(&ia), Some(&ib)) = (index.get(&a), index.get(&b)) {
                let (ra, rb) = (find(&mut parent, ia), find(&mut parent, ib));
                if ra != rb {
                    parent[rb] = ra;
                }
            }
        };
        let healthy = |h: HealthStatuses| {
            matches!(
                h,
                HealthStatuses::UpToDateHealthStatus | HealthStatuses::LostReferenceHealthStatus
            )
        };
        let line_on_solid = |r: &EntityRef| {
            on_solid(registry, r)
                && r.kind == EntityKind::Edge
                && registry.curve_of(r) == Some(EdgeCurve::Linear)
        };
        for contact in study.contacts().items() {
            if contact.is_suppressed()
                || !healthy(contact.health_status(registry))
                || contact.kind() == ContactTypes::FreeContactType
            {
                continue;
            }
            for p in contact
                .primary_entities()
                .iter()
                .filter(|r| registry.contains(r))
            {
                for s in contact
                    .secondary_entities()
                    .iter()
                    .filter(|r| registry.contains(r))
                {
                    if p.body == s.body || (structural && (line_on_solid(p) || line_on_solid(s))) {
                        continue;
                    }
                    union(p.body, s.body);
                }
            }
        }
        for connector in live_connectors(study).filter(|_| structural) {
            if !healthy(connector.health_status(registry)) {
                continue;
            }
            let (first, second): (Vec<EntityRef>, Vec<EntityRef>) = match connector.connector_type()
            {
                ConnectorTypes::BoltConnectorType => (
                    connector.bolt_head_location().into_iter().collect(),
                    connector.nut_or_thread_location().into_iter().collect(),
                ),
                ConnectorTypes::RigidBodyConnectorType => {
                    let t = connector.fixed_translations();
                    let r = connector.fixed_rotations();
                    if !(t.x && t.y && t.z && r.x && r.y && r.z) {
                        continue;
                    }
                    (
                        connector.anchor_point().to_vec(),
                        connector.dependent_entities().to_vec(),
                    )
                }
                ConnectorTypes::UnknownConnectorType => continue,
            };
            for p in first.iter().filter(|r| registry.contains(r)) {
                for s in second.iter().filter(|r| registry.contains(r)) {
                    union(p.body, s.body);
                }
            }
        }
        let mut roots: BTreeMap<usize, usize> = BTreeMap::new();
        let mut group_of = BTreeMap::new();
        for (i, b) in bodies.iter().enumerate() {
            let root = find(&mut parent, i);
            let next = roots.len();
            let g = *roots.entry(root).or_insert(next);
            group_of.insert(*b, g);
        }
        Self {
            group_of,
            count: roots.len(),
        }
    }
}

/// The rigid-body motions one constraint removes from the group of `r`.
fn removed_motions(
    c: &Constraint,
    r: &EntityRef,
    registry: &EntityRegistry,
    single_constraint: bool,
) -> u8 {
    let t = c.constrained_translations();
    let rot = c.constrained_rotations();
    match c.kind() {
        ConstraintTypes::FixedConstraintType
        | ConstraintTypes::PrescribedDisplacementConstraintType
        | ConstraintTypes::RemoteConstraintType => {
            let solid = on_solid(registry, r);
            let mut removed: u8 = if !solid {
                6
            } else if r.kind == EntityKind::Edge && registry.curve_of(r) == Some(EdgeCurve::Linear)
            {
                5
            } else if r.kind == EntityKind::Vertex {
                3
            } else {
                6
            };
            for fixed in [t.x, t.y, t.z] {
                if !fixed {
                    removed = removed.saturating_sub(1);
                }
            }
            let rotations_count =
                !solid || (single_constraint && c.kind() == ConstraintTypes::RemoteConstraintType);
            if rotations_count {
                for fixed in [rot.x, rot.y, rot.z] {
                    if !fixed {
                        removed = removed.saturating_sub(1);
                    }
                }
            }
            removed
        }
        ConstraintTypes::FrictionlessConstraintType => {
            if matches!(
                registry.surface_of(r),
                Some(FaceSurface::Cylindrical | FaceSurface::Conical)
            ) {
                4
            } else {
                3
            }
        }
        // A pin's mask holds its radial, axial and tangential axes.
        ConstraintTypes::PinConstraintType => {
            u8::from(t.x) + if t.y { 4 } else { 0 } + u8::from(t.z)
        }
        ConstraintTypes::UnknownConstraintType => 0,
    }
}

/// Pass 3: the rigid-body motions left free in one load case.
fn validate_dof(
    study: &Study,
    lc: &LoadCase,
    registry: &EntityRegistry,
    groups: &BodyGroups,
    variant: Variant,
    out: &mut Messages,
) {
    // Per group: the free motions and the smallest number one constraint
    // left free.
    let mut free = vec![6u8; groups.count];
    let mut residual = vec![6u8; groups.count];
    let constraints: Vec<&Constraint> = lc
        .constraints()
        .items()
        .iter()
        .filter(|c| {
            c.is_valid()
                && !c.is_suppressed()
                && matches!(
                    c.health_status(registry),
                    HealthStatuses::UpToDateHealthStatus
                        | HealthStatuses::LostReferenceHealthStatus
                )
        })
        .collect();
    let single = constraints.len() == 1;
    for c in &constraints {
        for r in c.entities().iter().filter(|r| registry.contains(r)) {
            let Some(&g) = groups.group_of.get(&r.body) else {
                continue;
            };
            let removed = removed_motions(c, r, registry, single).min(6);
            residual[g] = residual[g].min(6 - removed);
            free[g] -= removed.min(free[g]);
        }
    }
    let total = groups.count;
    let fully = free.iter().filter(|&&f| f == 6).count();
    let partly = free.iter().filter(|&&f| (1..6).contains(&f)).count();
    let maybe = free
        .iter()
        .zip(residual.iter())
        .filter(|&(&f, &r)| f == 0 && r > 0)
        .count();

    let rigid_body_modes = supports_remove_rigid_body_modes(study.setup_type())
        && study.settings().general.remove_rigid_body_modes();
    let hard = match variant {
        Variant::Static | Variant::ThermalStress => !rigid_body_modes,
        Variant::Modal => false,
    };
    let suffix = case_suffix(study, lc);
    let push = |out: &mut Messages, error: bool, rule: &'static str, text: String| {
        if error {
            out.error(rule, text);
        } else {
            out.warning(rule, text);
        }
    };
    if fully == total {
        push(
            out,
            hard,
            rules::NO_CONSTRAINT,
            format!("No body is held by a structural constraint{suffix}."),
        );
        if hard {
            out.warning(
                rules::RIGID_BODY_MODES_HINT,
                "If the loads are in equilibrium, removing rigid-body modes can stand in for \
                 the missing constraints."
                    .to_owned(),
            );
        }
    } else if fully + partly == total {
        out.warning(
            rules::NOT_ENOUGH_CONSTRAINTS,
            format!(
                "The structural constraints{suffix} may not hold the model in every direction."
            ),
        );
    }
    if total < 2 {
        return;
    }
    if fully > 0 {
        push(
            out,
            hard,
            rules::FREE_GROUPS,
            format!("{fully} group(s) of bodies are not held by any constraint{suffix}."),
        );
    }
    if partly > 0 {
        out.warning(
            rules::PARTLY_FREE_GROUPS,
            format!("{partly} group(s) of bodies are only held in some directions{suffix}."),
        );
    } else if maybe > 0 {
        out.warning(
            rules::MAYBE_FREE_GROUPS,
            format!("{maybe} group(s) of bodies may still move{suffix}."),
        );
    }
}

// -- contacts against connectors --------------------------------------------------------

/// Pass 4: a bonded contact between the same two bodies a connector joins.
fn validate_contact_connector_conflicts(
    study: &Study,
    registry: &EntityRegistry,
    out: &mut Messages,
) {
    let pair = |first: Option<&EntityRef>, second: Option<&EntityRef>| match (first, second) {
        (Some(a), Some(b)) => Some((a.body, b.body)),
        _ => None,
    };
    let connectors: Vec<(&Connector, (u32, u32))> = live_connectors(study)
        .filter(|c| c.health_status(registry) == HealthStatuses::UpToDateHealthStatus)
        .filter_map(|c| {
            let bodies = match c.connector_type() {
                ConnectorTypes::BoltConnectorType => pair(
                    c.bolt_head_location().as_ref(),
                    c.nut_or_thread_location().as_ref(),
                ),
                ConnectorTypes::RigidBodyConnectorType => {
                    pair(c.anchor_point().first(), c.dependent_entities().first())
                }
                ConnectorTypes::UnknownConnectorType => None,
            }?;
            Some((c, bodies))
        })
        .collect();
    if connectors.is_empty() {
        return;
    }
    let mut reported: BTreeSet<(usize, usize)> = BTreeSet::new();
    for (ci, contact) in study.contacts().items().enumerate() {
        if contact.is_suppressed()
            || contact.kind() != ContactTypes::BondedContactType
            || contact.health_status(registry) != HealthStatuses::UpToDateHealthStatus
        {
            continue;
        }
        let Some((a, b)) = pair(
            contact.primary_entities().first(),
            contact.secondary_entities().first(),
        ) else {
            continue;
        };
        for (ki, (connector, (p, s))) in connectors.iter().enumerate() {
            if ((a, b) == (*p, *s) || (a, b) == (*s, *p)) && reported.insert((ci, ki)) {
                out.warning(
                    rules::CONTACT_DUPLICATES_CONNECTOR,
                    format!(
                        "Bonded contact \"{}\" joins the same bodies as connector \"{}\"; \
                         the contact is ignored.",
                        contact.name(),
                        connector.name()
                    ),
                );
            }
        }
    }
}

// -- thermal ----------------------------------------------------------------------------

/// The electronics-cooling rules. The study has one load case; loads are
/// grouped by body, a multi-body load counting once toward each body.
fn run_electronics_cooling(study: &Study, out: &mut Messages) {
    let mut heat_counts: BTreeMap<u32, usize> = BTreeMap::new();
    let mut fan_counts: BTreeMap<u32, usize> = BTreeMap::new();
    let mut sink_counts: BTreeMap<u32, usize> = BTreeMap::new();
    let mut heat_load_count = 0usize;
    let loads = study
        .load_cases()
        .items()
        .iter()
        .filter(|lc| lc.is_valid())
        .flat_map(|lc| lc.loads().items().iter())
        .filter(|l| l.is_valid() && !l.is_suppressed());
    for l in loads {
        let counts = match l.kind() {
            LoadTypes::ThermalInternalHeatLoadType => {
                if l.heat_power().is_some_and(|p| p <= 0.0) {
                    out.error(
                        rules::HEAT_POWER_NOT_POSITIVE,
                        format!("The heat power of load \"{}\" must be positive.", l.name()),
                    );
                }
                heat_load_count += 1;
                &mut heat_counts
            }
            LoadTypes::FanAttributeLoadType => &mut fan_counts,
            LoadTypes::HeatSinkLoadType => &mut sink_counts,
            _ => continue,
        };
        for body in distinct_bodies(l) {
            *counts.entry(body).or_insert(0) += 1;
        }
    }
    if heat_load_count == 0 {
        out.error(
            rules::NO_HEAT_SOURCE,
            "An electronics-cooling study needs at least one internal heat load.".to_owned(),
        );
    }
    for body in heat_counts.keys() {
        if fan_counts.get(body).copied().unwrap_or(0) >= 1
            || sink_counts.get(body).copied().unwrap_or(0) >= 1
        {
            out.error(
                rules::HEAT_WITH_FAN_OR_SINK,
                "A body with a heat load cannot also carry a fan or a heat sink.".to_owned(),
            );
        }
    }
    for &count in fan_counts.values() {
        if count >= 2 {
            out.error(
                rules::SEVERAL_FANS,
                "A body carries more than one fan.".to_owned(),
            );
        }
    }
    for &count in sink_counts.values() {
        if count >= 2 {
            out.error(
                rules::SEVERAL_SINKS,
                "A body carries more than one heat sink.".to_owned(),
            );
        }
    }
    for &count in heat_counts.values() {
        if count >= 2 {
            out.warning(
                rules::SEVERAL_HEAT_LOADS,
                "A body carries more than one heat load; only one is used.".to_owned(),
            );
        }
    }
}

/// The distinct body ids a load's entities reference, in first-reference order.
fn distinct_bodies(load: &Load) -> Vec<u32> {
    let mut bodies: Vec<u32> = Vec::new();
    for e in load.entities() {
        if !bodies.contains(&e.body) {
            bodies.push(e.body);
        }
    }
    bodies
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::OwnerId;
    use crate::loads::VectorDefinition;
    use crate::values::AxisMaskDefinition;
    use cw_math::Vector3;

    const ERROR: PrecheckMessageSeverities =
        PrecheckMessageSeverities::ErrorPrecheckMessageSeverity;
    const WARNING: PrecheckMessageSeverities =
        PrecheckMessageSeverities::WarningPrecheckMessageSeverity;

    /// A body with two planar faces and a vertex; returns (body, faces, vertex).
    fn add_body(r: &mut EntityRegistry) -> (u32, [EntityRef; 2], EntityRef) {
        let body = r.add_body();
        let a = r.add_face_with_surface(body, FaceSurface::Planar).unwrap();
        let b = r.add_face_with_surface(body, FaceSurface::Planar).unwrap();
        let v = r.add_entity(body, EntityKind::Vertex).unwrap();
        (body, [a, b], v)
    }

    fn study(kind: StudyTypes, r: &EntityRegistry) -> Study {
        Study::new(1, kind, None, 1, OwnerId(7), 0, r).unwrap()
    }

    fn check(
        s: &Study,
        r: &EntityRegistry,
    ) -> (
        PrecheckStates,
        Vec<(&'static str, PrecheckMessageSeverities)>,
    ) {
        let (state, messages) = run_study_precheck(s, r);
        let rules = messages
            .iter()
            .map(|m| {
                let id: &'static str = all_rules()
                    .into_iter()
                    .find(|id| *id == m.rule())
                    .expect("known rule");
                (id, m.severity())
            })
            .collect();
        (state, rules)
    }

    fn all_rules() -> Vec<&'static str> {
        use rules::*;
        vec![
            REFINEMENT_WITH_LOAD_CASES,
            BOLT_HEAD,
            BOLT_NUT,
            BOLT_THREADS,
            DUPLICATE_CONSTRAINT,
            CONSTRAINTS_ON_SURFACES,
            INVALID_LOAD,
            LOAD_LOST_TARGETS,
            LOAD_PARTLY_CONSTRAINED,
            LOAD_FULLY_CONSTRAINED,
            HYDROSTATIC_WITHOUT_GRAVITY,
            INVALID_POINT_MASS,
            POINT_MASS_LOST_TARGETS,
            NO_LOADS_WITH_POINT_MASS,
            POINT_MASS_WITHOUT_GRAVITY,
            POINT_MASS_PARTLY_CONSTRAINED,
            POINT_MASS_FULLY_CONSTRAINED,
            LOADS_ON_SURFACES,
            NO_STRUCTURAL_LOAD,
            NO_LOAD_BESIDES_GRAVITY,
            LOADS_ON_FIXED,
            MODAL_LOADS_IGNORED,
            MODAL_NO_LOAD,
            NO_CONSTRAINT,
            RIGID_BODY_MODES_HINT,
            NOT_ENOUGH_CONSTRAINTS,
            FREE_GROUPS,
            PARTLY_FREE_GROUPS,
            MAYBE_FREE_GROUPS,
            CONTACT_DUPLICATES_CONNECTOR,
            NO_THERMAL_LOAD,
            THERMALLY_FREE_GROUPS,
            NO_HEAT_SINK,
            HEAT_POWER_NOT_POSITIVE,
            NO_HEAT_SOURCE,
            HEAT_WITH_FAN_OR_SINK,
            SEVERAL_FANS,
            SEVERAL_SINKS,
            SEVERAL_HEAT_LOADS,
        ]
    }

    fn mask(x: bool, y: bool, z: bool) -> Option<AxisMaskDefinition> {
        Some(AxisMaskDefinition::create(x, y, z))
    }

    fn fix(s: &mut Study, r: &EntityRegistry, refs: Vec<EntityRef>, m: Option<AxisMaskDefinition>) {
        let cs = s.load_cases_mut().items_mut()[0].constraints_mut();
        let input = cs.create_fixed_constraint_input(refs, m);
        cs.add(Some(&input), r).unwrap();
    }

    fn force(s: &mut Study, r: &EntityRegistry, refs: Vec<EntityRef>) {
        let loads = s.load_cases_mut().items_mut()[0].loads_mut();
        let f = VectorDefinition::create_by_vector(Vector3::new(0.0, 0.0, -10.0)).unwrap();
        let input = loads.create_force_load_input(refs, f).unwrap();
        loads.add(Some(&input), r).unwrap();
    }

    fn gravity_off(s: &mut Study) {
        for l in s.load_cases_mut().items_mut()[0].loads_mut().items_mut() {
            if l.kind() == LoadTypes::GravityLoadType {
                l.set_suppressed(true).unwrap();
            }
        }
    }

    #[test]
    fn free_model_cannot_be_solved() {
        let mut r = EntityRegistry::new();
        add_body(&mut r);
        let s = study(StudyTypes::LinearStaticStressStudyType, &r);
        let (state, found) = check(&s, &r);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(
            found,
            [
                (rules::NO_CONSTRAINT, ERROR),
                (rules::RIGID_BODY_MODES_HINT, WARNING)
            ]
        );
    }

    #[test]
    fn fixed_face_with_gravity_is_ready() {
        let mut r = EntityRegistry::new();
        let (_, [a, _], _) = add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        fix(&mut s, &r, vec![a], None);
        assert_eq!(
            check(&s, &r),
            (PrecheckStates::ReadyToSolvePrecheckState, vec![])
        );
    }

    #[test]
    fn removing_rigid_body_modes_turns_the_free_model_into_a_warning() {
        let mut r = EntityRegistry::new();
        add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        s.settings.general.remove_rigid_body_modes = true;
        let (state, found) = check(&s, &r);
        assert_eq!(state, PrecheckStates::ReadyToSolveWithWarningsPrecheckState);
        assert_eq!(found, [(rules::NO_CONSTRAINT, WARNING)]);
    }

    #[test]
    fn an_unheld_second_body_blocks_the_solve() {
        let mut r = EntityRegistry::new();
        let (_, [a, _], _) = add_body(&mut r);
        add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        fix(&mut s, &r, vec![a], None);
        assert_eq!(check(&s, &r).1, [(rules::FREE_GROUPS, ERROR)]);
    }

    #[test]
    fn a_bonded_contact_joins_the_bodies() {
        let mut r = EntityRegistry::new();
        let (_, [a, a2], _) = add_body(&mut r);
        let (_, [b, _], _) = add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        fix(&mut s, &r, vec![a], None);
        let contacts = s.contacts_mut();
        let mut input = contacts.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![a2], &r).unwrap();
        input.set_secondary_entities(vec![b], &r).unwrap();
        contacts.add(&input, &r).unwrap();
        assert_eq!(
            check(&s, &r),
            (PrecheckStates::ReadyToSolvePrecheckState, vec![])
        );
    }

    #[test]
    fn a_partial_fixture_leaves_motions_free() {
        let mut r = EntityRegistry::new();
        let (_, [a, _], v) = add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        fix(&mut s, &r, vec![a], mask(true, false, false));
        assert_eq!(check(&s, &r).1, [(rules::NOT_ENOUGH_CONSTRAINTS, WARNING)]);
        // A vertex holds three motions only.
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        fix(&mut s, &r, vec![v], None);
        assert_eq!(check(&s, &r).1, [(rules::NOT_ENOUGH_CONSTRAINTS, WARNING)]);
    }

    #[test]
    fn a_second_constraint_on_the_same_axis_is_reported() {
        let mut r = EntityRegistry::new();
        let (_, [a, _], _) = add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        fix(&mut s, &r, vec![a], None);
        fix(&mut s, &r, vec![a], mask(false, false, true));
        assert_eq!(check(&s, &r).1, [(rules::DUPLICATE_CONSTRAINT, WARNING)]);
    }

    #[test]
    fn loads_on_fully_fixed_entities_load_nothing() {
        let mut r = EntityRegistry::new();
        let (body, [a, _], _) = add_body(&mut r);
        let edge = r.add_edge_with_curve(body, EdgeCurve::Linear).unwrap();
        assert!(r.link_edge_face(edge, a));
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        gravity_off(&mut s);
        fix(&mut s, &r, vec![a], None);
        force(&mut s, &r, vec![a]);
        assert_eq!(
            check(&s, &r).1,
            [
                (rules::LOAD_FULLY_CONSTRAINED, WARNING),
                (rules::LOADS_ON_FIXED, ERROR)
            ]
        );
        // The face also holds its edges.
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        gravity_off(&mut s);
        fix(&mut s, &r, vec![a], None);
        force(&mut s, &r, vec![edge]);
        assert_eq!(
            check(&s, &r).1,
            [
                (rules::LOAD_FULLY_CONSTRAINED, WARNING),
                (rules::LOADS_ON_FIXED, ERROR)
            ]
        );
    }

    #[test]
    fn a_load_on_a_partly_fixed_face_still_loads() {
        let mut r = EntityRegistry::new();
        let (_, [a, _], _) = add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        gravity_off(&mut s);
        fix(&mut s, &r, vec![a], mask(true, false, false));
        force(&mut s, &r, vec![a]);
        assert_eq!(
            check(&s, &r).1,
            [
                (rules::LOAD_PARTLY_CONSTRAINED, WARNING),
                (rules::NOT_ENOUGH_CONSTRAINTS, WARNING)
            ]
        );
    }

    #[test]
    fn missing_loads_and_prescribed_motion() {
        let mut r = EntityRegistry::new();
        let (_, [a, b], _) = add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        gravity_off(&mut s);
        fix(&mut s, &r, vec![a], None);
        assert_eq!(check(&s, &r).1, [(rules::NO_STRUCTURAL_LOAD, ERROR)]);
        // A nonzero prescribed displacement over two entities is a load.
        let cs = s.load_cases_mut().items_mut()[0].constraints_mut();
        let input = cs.create_prescribed_displacement_constraint_input(
            vec![b],
            mask(true, false, false),
            Some(Vector3::new(0.1, 0.0, 0.0)),
        );
        cs.add(Some(&input), &r).unwrap();
        assert_eq!(check(&s, &r).1, []);
    }

    #[test]
    fn surface_bodies_are_left_out() {
        let mut r = EntityRegistry::new();
        let (body, [a, _], _) = add_body(&mut r);
        r.mark_body_sheet(body);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        fix(&mut s, &r, vec![a], None);
        // On a surface body the rotations count too, and a fixed constraint
        // holds translations only.
        assert_eq!(
            check(&s, &r).1,
            [
                (rules::CONSTRAINTS_ON_SURFACES, ERROR),
                (rules::NOT_ENOUGH_CONSTRAINTS, WARNING)
            ]
        );
    }

    #[test]
    fn hydrostatic_pressure_needs_gravity() {
        let mut r = EntityRegistry::new();
        let (_, [a, b], _) = add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        gravity_off(&mut s);
        fix(&mut s, &r, vec![a], None);
        s.load_cases_mut().items_mut()[0]
            .loads_mut()
            .add_hydrostatic_pressure(vec![b], 1.0, &r)
            .unwrap();
        assert_eq!(
            check(&s, &r).1,
            [(rules::HYDROSTATIC_WITHOUT_GRAVITY, ERROR)]
        );
    }

    #[test]
    fn point_masses_need_gravity() {
        let mut r = EntityRegistry::new();
        let (_, [a, b], _) = add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        fix(&mut s, &r, vec![a], None);
        let input = s
            .point_masses()
            .unwrap()
            .create_manual_point_mass_input(vec![b], 1.0)
            .unwrap();
        s.add_point_mass(&input, &r).unwrap();
        gravity_off(&mut s);
        assert_eq!(check(&s, &r).1, [(rules::NO_LOADS_WITH_POINT_MASS, ERROR)]);
        force(&mut s, &r, vec![b]);
        assert_eq!(
            check(&s, &r).1,
            [(rules::POINT_MASS_WITHOUT_GRAVITY, WARNING)]
        );
    }

    #[test]
    fn modal_loads_are_ignored_without_preloaded_modes() {
        let mut r = EntityRegistry::new();
        let (_, [a, b], _) = add_body(&mut r);
        let mut s = study(StudyTypes::ModalFrequenciesStudyType, &r);
        fix(&mut s, &r, vec![a], None);
        force(&mut s, &r, vec![b]);
        assert!(
            check(&s, &r)
                .1
                .contains(&(rules::MODAL_LOADS_IGNORED, WARNING))
        );
        // A free modal model is legal: no error.
        let s = study(StudyTypes::ModalFrequenciesStudyType, &r);
        assert_ne!(
            check(&s, &r).0,
            PrecheckStates::NotReadyToSolvePrecheckState
        );
    }

    #[test]
    fn refinement_needs_a_single_load_case() {
        let mut r = EntityRegistry::new();
        let (_, [a, _], _) = add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        fix(&mut s, &r, vec![a], None);
        s.settings.adaptive.maximum_number_of_refinements = 2;
        assert_eq!(check(&s, &r).1, []);
        s.load_cases_mut().add("Second", &r).unwrap();
        assert_eq!(
            check(&s, &r).1.first(),
            Some(&(rules::REFINEMENT_WITH_LOAD_CASES, ERROR))
        );
    }

    #[test]
    fn a_bonded_contact_beside_a_connector_is_reported() {
        let mut r = EntityRegistry::new();
        let (_, [a, a2], _) = add_body(&mut r);
        let (_, [b, _], bv) = add_body(&mut r);
        let mut s = study(StudyTypes::LinearStaticStressStudyType, &r);
        fix(&mut s, &r, vec![a], None);
        let contacts = s.contacts_mut();
        let mut input = contacts.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![a2], &r).unwrap();
        input.set_secondary_entities(vec![b], &r).unwrap();
        contacts.add(&input, &r).unwrap();
        let connectors = s.connectors_mut().unwrap();
        let input = connectors
            .create_rigid_body_connector_input(vec![bv], vec![a2])
            .unwrap();
        connectors.add(Some(&input), &r).unwrap();
        assert_eq!(
            check(&s, &r).1,
            [(rules::CONTACT_DUPLICATES_CONNECTOR, WARNING)]
        );
    }

    #[test]
    fn thermal_stress_needs_constraints_and_a_thermal_load_but_no_structural_load() {
        let mut r = EntityRegistry::new();
        let (_, [a, b], _) = add_body(&mut r);
        let mut s = study(StudyTypes::ThermalStressStudyType, &r);
        assert_eq!(
            check(&s, &r).1,
            [
                (rules::NO_THERMAL_LOAD, ERROR),
                (rules::NO_CONSTRAINT, ERROR),
                (rules::RIGID_BODY_MODES_HINT, WARNING),
                (rules::THERMALLY_FREE_GROUPS, WARNING)
            ]
        );
        gravity_off(&mut s);
        fix(&mut s, &r, vec![a], None);
        let loads = s.load_cases_mut().items_mut()[0].loads_mut();
        let input = loads
            .create_applied_temperature_load_input(vec![b], 350.0)
            .unwrap();
        loads.add(Some(&input), &r).unwrap();
        assert_eq!(check(&s, &r).1, []);
    }

    #[test]
    fn thermal_bodies_need_a_load_or_a_contact_and_heat_needs_a_sink() {
        let mut r = EntityRegistry::new();
        let (_, [a, a2], _) = add_body(&mut r);
        let (_, [b, _], _) = add_body(&mut r);
        let mut s = study(StudyTypes::ThermalStudyType, &r);
        let loads = s.load_cases_mut().items_mut()[0].loads_mut();
        let input = loads
            .create_thermal_internal_heat_load_input(vec![a], 5.0, false)
            .unwrap();
        loads.add(Some(&input), &r).unwrap();
        assert_eq!(
            check(&s, &r).1,
            [
                (rules::THERMALLY_FREE_GROUPS, ERROR),
                (rules::NO_HEAT_SINK, ERROR)
            ]
        );
        let contacts = s.contacts_mut();
        let mut input = contacts.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![a2], &r).unwrap();
        input.set_secondary_entities(vec![b], &r).unwrap();
        contacts.add(&input, &r).unwrap();
        let loads = s.load_cases_mut().items_mut()[0].loads_mut();
        let input = loads
            .create_applied_temperature_load_input(vec![b], 300.0)
            .unwrap();
        loads.add(Some(&input), &r).unwrap();
        assert_eq!(
            check(&s, &r),
            (PrecheckStates::ReadyToSolvePrecheckState, vec![])
        );
    }
}

#[cfg(test)]
mod snapshot_tests {
    use crate::constraints::OwnerId;
    use crate::enums::{PrecheckStates, StudyTypes};
    use crate::precheck::rules;
    use crate::reference::{EntityRegistry, FaceSurface};
    use crate::study::Study;

    /// Reading the messages takes a snapshot; a later change shows only on
    /// the next read.
    #[test]
    fn reading_the_precheck_takes_a_new_snapshot() {
        let mut r = EntityRegistry::new();
        let body = r.add_body();
        let face = r.add_face_with_surface(body, FaceSurface::Planar).unwrap();
        let mut s = Study::new(
            1,
            StudyTypes::LinearStaticStressStudyType,
            None,
            1,
            OwnerId(7),
            0,
            &r,
        )
        .unwrap();
        assert_eq!(s.precheck_state(), PrecheckStates::UnknownPrecheckState);
        assert_eq!(
            s.evaluate_precheck_messages(&r)[0].rule(),
            rules::NO_CONSTRAINT
        );
        let cs = s.load_cases_mut().items_mut()[0].constraints_mut();
        let input = cs.create_fixed_constraint_input(vec![face], None);
        cs.add(Some(&input), &r).unwrap();
        // The stored snapshot still shows the old finding.
        assert_eq!(s.precheck_messages()[0].rule(), rules::NO_CONSTRAINT);
        assert_eq!(
            s.evaluate_precheck_state(&r),
            PrecheckStates::ReadyToSolvePrecheckState
        );
        assert!(s.precheck_messages().is_empty());
    }
}
