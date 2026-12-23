//! The job XML writers of §6.1: the six files the local solve pipeline
//! writes into the solver's job folder (§6.3) and the solver front end
//! reads back on the next solve.
//!
//! Element and attribute names come from the controller's string data (the
//! §6.6 vocabulary); the nesting and ordering are the settled reading of
//! §6.1/§6.3 (the exact order of each writer is an open spec
//! question U-16). The conventions below are the port's documented reading:
//!
//! - `<?xml version="1.0" encoding="UTF-8"?>` declaration, two-space
//!   indentation, one element per line, a trailing newline after the root;
//! - attribute values XML-escaped (`&`, `<`, `>`, `"`), booleans `"1"`/`"0"`,
//!   floats in their shortest round-trip decimal form;
//! - vectors as one attribute with the three components joined by `';'`;
//! - entity references as `"{body}.{entity}"` (face/edge/vertex) or
//!   `"{body}"` (whole body), lists as the keys joined by `';'`;
//! - an element without content is written self-closing.
//!
//! The writers take the live collections of a study; the solve pipeline calls
//! them between the precheck and the solver start, so a deleted study never
//! reaches them (the two writers that take a [`Study`] still report code 4
//! for it, and the contact writers document their live-collection contract).
//! The file-name constants export the §6.3 literals for the pipeline's
//! job-folder paths.

use cw_math::Vector3;

use crate::contacts::Contacts;
use crate::enums::{LoadTypes, LocalMeshSizeTypes, StudyTypes};
use crate::error::{ErrorCode, SimError};
use crate::loads::Load;
use crate::meshcontrols::LocalMeshControl;
use crate::reference::{EntityKind, EntityRef, EntityRegistry};
use crate::settings;
use crate::study::Study;

/// The `clientname` attribute of `resultsAttribs.xml`: the port's client
/// name; the reference fixture's value is an open question (U-16).
pub const CLIENT_NAME: &str = "cw-simulation";

/// `solverContacts.xml` (§6.3): the study's live contacts.
pub const SOLVER_CONTACTS_FILE: &str = "solverContacts.xml";
/// `resultsAttribs.xml` (§6.3): solver type, convergence, loads, materials.
pub const RESULTS_ATTRIBS_FILE: &str = "resultsAttribs.xml";
/// `contactsOutput.xml` (§6.3): the detected automatic connectors.
pub const CONTACTS_OUTPUT_FILE: &str = "contactsOutput.xml";
/// `contactsSettings.xml` (§6.3): the contact generation settings.
pub const CONTACTS_SETTINGS_FILE: &str = "contactsSettings.xml";
/// `meshSettings.xml` (§6.3): the global and local mesh settings.
pub const MESH_SETTINGS_FILE: &str = "meshSettings.xml";
/// `modelAttribs.xml` (§6.3): the model attributes (bodies and counts).
pub const MODEL_ATTRIBS_FILE: &str = "modelAttribs.xml";

/// The XML declaration every job file starts with (§6.6 writers).
const XML_DECL: &str = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";

/// The code-4 error of a deleted study: every job write on it fails.
fn study_deleted() -> SimError {
    SimError::new(
        ErrorCode::UnderlyingObjectDeleted,
        "the study has been deleted",
    )
}

/// Escapes an attribute value per the XML rules (`&`, `<`, `>`, `"`).
fn xml_escape_attr(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            _ => out.push(c),
        }
    }
    out
}

/// The entity key of a reference (`ent1`/`ent2`/`bodyRefKey` values):
/// `"{body}.{entity}"` for a face/edge/vertex, `"{body}"` for a whole body.
fn entity_key(r: &EntityRef) -> String {
    if r.kind == EntityKind::Body {
        r.body.to_string()
    } else {
        format!("{}.{}", r.body, r.entity)
    }
}

/// A list of entity references as the `';'`-joined keys of §6.6.
fn join_keys(refs: &[EntityRef]) -> String {
    let mut out = String::new();
    for (i, r) in refs.iter().enumerate() {
        if i > 0 {
            out.push(';');
        }
        out.push_str(&entity_key(r));
    }
    out
}

/// A vector as one `';'`-joined attribute value (the components in order).
fn vector_attr(v: &Vector3) -> String {
    format!("{};{};{}", v.x, v.y, v.z)
}

/// A boolean attribute value: `"1"` for true, `"0"` for false.
const fn bool_attr(v: bool) -> &'static str {
    if v { "1" } else { "0" }
}

/// The self-closing study-type tag of §6.6; electronics cooling, injection
/// molding, generative and unknown studies have no tag.
const fn study_case_tag(study_type: StudyTypes) -> Option<&'static str> {
    match study_type {
        StudyTypes::LinearStaticStressStudyType => Some("SimCaseLSS"),
        StudyTypes::ModalFrequenciesStudyType => Some("SimCaseModalFrequencies"),
        StudyTypes::ThermalStudyType => Some("SimCaseThermalSteady"),
        StudyTypes::ThermalStressStudyType => Some("SimCaseThermalStress"),
        StudyTypes::StructuralBucklingStudyType => Some("SimCaseStructuralBuckling"),
        StudyTypes::ElectronicsCoolingStudyType
        | StudyTypes::InjectionMoldingStudyType
        | StudyTypes::GenerativeStudyType
        | StudyTypes::UnknownStudyType => None,
    }
}

/// The dedicated load tag of §6.6; every other kind is the generic `load`
/// element carrying its API type value.
const fn load_tag(kind: LoadTypes) -> Option<&'static str> {
    match kind {
        LoadTypes::GravityLoadType => Some("Gravity"),
        LoadTypes::AppliedTemperatureLoadType => Some("TemperatureLoad"),
        LoadTypes::ThermalConvectionLoadType => Some("ConvectionLoad"),
        LoadTypes::RadiationLoadType => Some("RadiationLoad"),
        LoadTypes::ThermalSurfaceHeatLoadType => Some("HeatFluxLoad"),
        _ => None,
    }
}

/// One live load of the active load case (§6.6 analysis-setup vocabulary):
/// the dedicated tags carry their own value members; the generic `load`
/// element carries the pressure (kinds 1-2) or the direction-definition
/// magnitude (kinds 3-5) as `loadValue`. The direction encoding is omitted
/// (U-16). A value member the API never leaves unset is still written only
/// when present, so a hand-built input cannot emit an empty attribute.
fn write_load_line(load: &Load) -> String {
    let kind = load.kind();
    let mut out = match load_tag(kind) {
        Some(tag) => format!("    <{tag}"),
        None => format!("    <load loadType=\"{}\"", kind as i32),
    };
    out.push_str(&format!(
        " entities=\"{}\"",
        xml_escape_attr(&join_keys(load.entities()))
    ));
    match kind {
        LoadTypes::GravityLoadType => {
            if let Some(acc) = load.acceleration() {
                out.push_str(&format!(" acceleration=\"{}\"", vector_attr(&acc)));
            }
        }
        LoadTypes::AppliedTemperatureLoadType => {
            if let Some(t) = load.temperature() {
                out.push_str(&format!(" temperature=\"{t}\""));
            }
        }
        LoadTypes::ThermalConvectionLoadType => {
            if let Some(c) = load.convection_coefficient() {
                out.push_str(&format!(" convectionCoefficient=\"{c}\""));
            }
            if let Some(t) = load.ambient_temperature() {
                out.push_str(&format!(" ambientTemperature=\"{t}\""));
            }
        }
        LoadTypes::RadiationLoadType => {
            if let Some(e) = load.emissivity() {
                out.push_str(&format!(" emissivity=\"{e}\""));
            }
            if let Some(t) = load.ambient_temperature() {
                out.push_str(&format!(" ambientTemperature=\"{t}\""));
            }
        }
        LoadTypes::ThermalSurfaceHeatLoadType => {
            if let Some(p) = load.heat_power() {
                out.push_str(&format!(" heatPower=\"{p}\""));
            }
        }
        LoadTypes::PressureLoadType | LoadTypes::HydrostaticPressureLoadType => {
            out.push_str(&format!(" loadValue=\"{}\"", load.pressure()));
        }
        LoadTypes::ForceLoadType | LoadTypes::MomentLoadType | LoadTypes::BearingLoadType => {
            if let Some(magnitude) = load.definition().map(|def| def.magnitude()) {
                out.push_str(&format!(" loadValue=\"{magnitude}\""));
            }
        }
        _ => {}
    }
    if let Some(remote) = load.remote_position() {
        out.push_str(&format!(" remotePosition=\"{}\"", vector_attr(&remote)));
    }
    out.push_str("/>\n");
    out
}

/// Writes `solverContacts.xml` (§6.1): one
/// `<contact>` per live contact (suppressed included), with the API type
/// value, the name, both entity sets and the optional stiffness scaling
/// factor.
///
/// The collection must be live: the solve pipeline calls the writers on the
/// study it is about to solve, so a deleted study's contacts never reach
/// this writer.
#[must_use]
pub fn write_solver_contacts(contacts: &Contacts) -> String {
    let mut items = contacts.items().peekable();
    let mut out = String::from(XML_DECL);
    if items.peek().is_none() {
        out.push_str("<contacts/>\n");
        return out;
    }
    out.push_str("<contacts>\n");
    for contact in items {
        out.push_str(&format!(
            "  <contact type=\"{}\" displayName=\"{}\" ent1=\"{}\" ent2=\"{}\"",
            contact.kind() as i32,
            xml_escape_attr(contact.name()),
            xml_escape_attr(&join_keys(contact.primary_entities())),
            xml_escape_attr(&join_keys(contact.secondary_entities())),
        ));
        if let Some(factor) = contact.stiffness_factor() {
            out.push_str(&format!(" stiffnessN=\"{factor}\""));
        }
        out.push_str("/>\n");
    }
    out.push_str("</contacts>\n");
    out
}

/// Writes `resultsAttribs.xml` (§6.1): the client
/// and solver type, the study-type tag, the convergence settings of the
/// adaptive study types (the vocabulary's `numHrefinements` spelling kept),
/// the active load case with its live loads, and one material element per
/// live assignment — a body without a material override gets the bare
/// reference (§13: the design material's identity cannot be resolved).
///
/// # Errors
/// Code 4 when the study is deleted.
pub fn write_analysis_setup(study: &Study) -> Result<String, SimError> {
    if study.is_deleted() {
        return Err(study_deleted());
    }
    let mut out = String::from(XML_DECL);
    out.push_str(&format!(
        "<resultsAttribs clientname=\"{CLIENT_NAME}\" solverType=\"cw-solver\">\n"
    ));
    if let Some(t) = study.thermal_transient_settings() {
        // A transient thermal study: its tag carries the initial
        // temperature, the end time and the output interval (an output
        // count becomes the interval that spaces that many outputs over the
        // end time).
        let interval = match t.output_interval_type() {
            crate::transient::OutputIntervalType::ActualTime => t.output_interval(),
            crate::transient::OutputIntervalType::TotalNumber => {
                t.end_time() / f64::from(t.output_count().max(1))
            }
        };
        out.push_str(&format!(
            "  <{} globalInitialTemperature=\"{}\" EndTime=\"{}\" OutputInterval=\"{}\"/>\n",
            crate::transient::CASE_TAG,
            t.initial_temperature(),
            t.end_time(),
            interval
        ));
    } else if let Some(tag) = study_case_tag(study.study_type()) {
        out.push_str(&format!("  <{tag}/>\n"));
    }
    if settings::has_adaptive_refinement(study.setup_type()) {
        let settings = study.settings();
        let adaptive = settings.adaptive_mesh_refinement_settings()?;
        out.push_str("  <convergenceSettings>\n");
        out.push_str(&format!(
            "    <convergenceThreshold value=\"{}\"/>\n",
            adaptive.results_convergence_tolerance()
        ));
        out.push_str(&format!(
            "    <numHrefinements value=\"{}\"/>\n",
            adaptive.maximum_number_of_refinements()
        ));
        out.push_str("  </convergenceSettings>\n");
    }
    if let Some(load_case) = study.load_cases().active_load_case()? {
        let live: Vec<&Load> = load_case
            .loads()
            .items()
            .iter()
            .filter(|load| load.is_valid())
            .collect();
        let name = xml_escape_attr(load_case.name());
        if live.is_empty() {
            out.push_str(&format!("  <loadCase name=\"{name}\"/>\n"));
        } else {
            out.push_str(&format!("  <loadCase name=\"{name}\">\n"));
            for load in live {
                out.push_str(&write_load_line(load));
            }
            out.push_str("  </loadCase>\n");
        }
    }
    for assignment in study.material_assignments().items() {
        if !assignment.is_valid() {
            continue;
        }
        match assignment.material() {
            Ok(material) => {
                out.push_str(&format!(
                    "  <material bodyRefKey=\"{}\" materialInternalName=\"{}\" ultimateStrength=\"{}\" yieldStrength=\"{}\" youngsModulus=\"{}\">\n",
                    assignment.body(),
                    xml_escape_attr(material.name()),
                    material.ultimate_tensile_strength(),
                    material.yield_strength(),
                    material.youngs_modulus(),
                ));
                out.push_str(&format!(
                    "    <density value=\"{}\"/>\n",
                    material.density()
                ));
                out.push_str("  </material>\n");
            }
            // No override: the design material's identity cannot be resolved
            // (§13), written as the bare body reference.
            Err(err) if err.code() == ErrorCode::BadApiCall => {
                out.push_str(&format!(
                    "  <material bodyRefKey=\"{}\"/>\n",
                    assignment.body()
                ));
            }
            Err(err) => return Err(err),
        }
    }
    out.push_str("</resultsAttribs>\n");
    Ok(out)
}

/// Writes `contactsOutput.xml` (§6.1): the
/// detected automatic connectors, one `<contact>` per pair, without a type.
///
/// The collection must be live (see [`write_solver_contacts`]).
#[must_use]
pub fn write_auto_contacts(contacts: &Contacts) -> String {
    let pairs = contacts.auto_connectors();
    let mut out = String::from(XML_DECL);
    if pairs.is_empty() {
        out.push_str("<contactsOutput/>\n");
        return out;
    }
    out.push_str("<contactsOutput>\n");
    for (primary, secondary) in pairs {
        out.push_str(&format!(
            "  <contact ent1=\"{}\" ent2=\"{}\"/>\n",
            xml_escape_attr(&entity_key(primary)),
            xml_escape_attr(&entity_key(secondary)),
        ));
    }
    out.push_str("</contactsOutput>\n");
    out
}

/// Writes `contactsSettings.xml` (§6.1): the
/// contact generation settings. The port exposes no generation settings
/// through its API surface (§9), so the writer emits the empty
/// `contactGeneration` node and the solver applies its defaults.
#[must_use]
pub fn write_contact_settings() -> String {
    format!("{XML_DECL}<contactsSettings>\n  <contactGeneration/>\n</contactsSettings>\n")
}

/// Writes `meshSettings.xml` (§6.1 the mesh-settings writer): the eight
/// global mesh settings (emitted unconditionally, §6.6 vocabulary), then one
/// `<LocalMeshSetting>` per live local mesh control — `avgSize` for an
/// absolute size, `multiplier` for the legacy multiplier size; controls with
/// an unknown size type are skipped and suppressed controls are written.
///
/// # Errors
/// Code 3 when the study type has no mesh settings; code 4 when the study is
/// deleted.
pub fn write_mesh_settings(study: &Study) -> Result<String, SimError> {
    if study.is_deleted() {
        return Err(study_deleted());
    }
    let settings = study.settings();
    let mesh = settings.mesh_settings()?;
    let mut out = String::from(XML_DECL);
    out.push_str(&format!(
        "<meshSettings meshSizeFraction=\"{}\" minSizeFraction=\"{}\" gradingFactor=\"{}\" keepElementsCurved=\"{}\" enablePartBased=\"{}\" meshSizeAbsolute=\"{}\" maxAspectRatio=\"{}\" maxTurnAngle=\"{}\">\n",
        mesh.model_based_element_size(),
        mesh.min_element_size(),
        mesh.max_adjacent_mesh_size_ratio(),
        bool_attr(mesh.is_creating_curved_mesh_elements()),
        bool_attr(mesh.is_scaling_mesh_size_per_part()),
        mesh.absolute_element_size(),
        mesh.max_aspect_ratio(),
        mesh.max_turn_angle(),
    ));
    let writable: Vec<&LocalMeshControl> = study
        .local_mesh_controls()
        .items()
        .iter()
        .filter(|control| {
            control.is_valid()
                && !matches!(
                    control.mesh_size_type(),
                    LocalMeshSizeTypes::UnknownLocalMeshSizeType
                )
        })
        .collect();
    if writable.is_empty() {
        out.push_str("  <LocalMeshSettings/>\n");
    } else {
        out.push_str("  <LocalMeshSettings>\n");
        for control in writable {
            match control.mesh_size_type() {
                LocalMeshSizeTypes::AbsoluteSizeType => out.push_str(&format!(
                    "    <LocalMeshSetting avgSize=\"{}\"/>\n",
                    control.mesh_size()
                )),
                LocalMeshSizeTypes::MultiplierSizeType => out.push_str(&format!(
                    "    <LocalMeshSetting multiplier=\"{}\"/>\n",
                    control.mesh_size()
                )),
                LocalMeshSizeTypes::UnknownLocalMeshSizeType => {}
            }
        }
        out.push_str("  </LocalMeshSettings>\n");
    }
    out.push_str("</meshSettings>\n");
    Ok(out)
}

/// Writes `modelAttribs.xml` (§6.1): one
/// `<bodyInfo>` body per live body of the registry with its entity counts,
/// the empty component/mapping/solver-attribute placeholders of the port
/// (§6.6: the port tracks no components, mappings or shell definitions).
/// `file_guid` is the caller-owned document identity of the solve folder.
#[must_use]
pub fn write_model_attributes(registry: &EntityRegistry, file_guid: &str) -> String {
    let bodies: Vec<u32> = registry.bodies().collect();
    let mut out = String::from(XML_DECL);
    out.push_str(&format!(
        "<modelAttribs fileGUID=\"{}\" componentCount=\"0\" bodyCount=\"{}\">\n",
        xml_escape_attr(file_guid),
        bodies.len(),
    ));
    if bodies.is_empty() {
        out.push_str("  <bodyInfo/>\n");
    } else {
        out.push_str("  <bodyInfo>\n");
        for body in bodies {
            // kind_counts order: Face, Edge, Vertex, Body.
            let counts = registry.kind_counts(body);
            out.push_str(&format!(
                "    <body index=\"{body}\" pointCount=\"0\" curveCount=\"0\" surfaceCount=\"0\" uVCurveCount=\"0\" vertexCount=\"{}\" edgeCount=\"{}\" faceCount=\"{}\"/>\n",
                counts[2], counts[1], counts[0],
            ));
        }
        out.push_str("  </bodyInfo>\n");
    }
    out.push_str("  <componentInfo/>\n");
    out.push_str("  <mappings/>\n");
    out.push_str("  <solverAttributes/>\n");
    out.push_str("  <ShellDefinitions/>\n");
    out.push_str("</modelAttribs>\n");
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::OwnerId;
    use crate::contacts::AutoContactPair;
    use crate::enums::{ContactTypes, LocalMeshControlTypes, LocalMeshSizeTypes};
    use crate::loads::{LoadInput, VectorDefinition};
    use crate::materials::Material;
    use crate::meshcontrols::LocalMeshControlInput;
    use crate::reference::{EntityKind, FaceSurface};

    fn owner() -> OwnerId {
        OwnerId(7)
    }

    /// A registry with one body (model 0) carrying a planar face, a
    /// cylindrical face and a vertex (the solve.rs fixture).
    fn registry_with_faces() -> (EntityRegistry, EntityRef, EntityRef, EntityRef) {
        let mut r = EntityRegistry::new();
        let body = r.add_body();
        let face = r
            .add_face_with_surface(body, FaceSurface::Planar)
            .expect("planar face");
        let cyl = r
            .add_face_with_surface(body, FaceSurface::Cylindrical)
            .expect("cylindrical face");
        let vertex = r.add_entity(body, EntityKind::Vertex).expect("vertex");
        (r, face, cyl, vertex)
    }

    fn study_of_type(study_type: StudyTypes, registry: &EntityRegistry) -> Study {
        Study::new(1, study_type, None, 1, owner(), 0, registry).expect("study creation")
    }

    fn lss(registry: &EntityRegistry) -> Study {
        study_of_type(StudyTypes::LinearStaticStressStudyType, registry)
    }

    // -- solverContacts.xml ---------------------------------------------------

    #[test]
    fn solver_contacts_empty() {
        let registry = EntityRegistry::new();
        let study = lss(&registry);
        assert_eq!(
            write_solver_contacts(study.contacts()),
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<contacts/>\n"
        );
    }

    #[test]
    fn solver_contacts_bonded_with_stiffness() {
        let (registry, face, cyl, _) = registry_with_faces();
        let mut study = lss(&registry);
        let mut input = study
            .contacts_mut()
            .create_bonded_contact_input(false, None);
        input
            .set_primary_entities(vec![face], &registry)
            .expect("primary set");
        input
            .set_secondary_entities(vec![cyl], &registry)
            .expect("secondary set");
        input.set_stiffness_factor(Some(1.5));
        let contact = study
            .contacts_mut()
            .add(&input, &registry)
            .expect("contact");
        assert_eq!(contact.kind(), ContactTypes::BondedContactType);
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<contacts>\n",
            "  <contact type=\"1\" displayName=\"Contact1\" ent1=\"0.1\" ent2=\"0.2\" stiffnessN=\"1.5\"/>\n",
            "</contacts>\n",
        );
        assert_eq!(write_solver_contacts(study.contacts()), expected);
    }

    // -- contactsOutput.xml ----------------------------------------------------

    #[test]
    fn auto_contacts_empty() {
        let registry = EntityRegistry::new();
        let study = lss(&registry);
        assert_eq!(
            write_auto_contacts(study.contacts()),
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<contactsOutput/>\n"
        );
    }

    #[test]
    fn auto_contacts_written_for_connector_pairs() {
        let (registry, face, cyl, _) = registry_with_faces();
        let mut study = lss(&registry);
        let pairs = [AutoContactPair {
            primary: face,
            secondary: cyl,
            connector: true,
        }];
        let changed = study
            .contacts_mut()
            .auto_generate(&pairs, &registry)
            .expect("auto generate");
        assert!(changed);
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<contactsOutput>\n",
            "  <contact ent1=\"0.1\" ent2=\"0.2\"/>\n",
            "</contactsOutput>\n",
        );
        assert_eq!(write_auto_contacts(study.contacts()), expected);
    }

    // -- contactsSettings.xml --------------------------------------------------

    #[test]
    fn contact_settings_is_the_empty_generation_node() {
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<contactsSettings>\n",
            "  <contactGeneration/>\n",
            "</contactsSettings>\n",
        );
        assert_eq!(write_contact_settings(), expected);
    }

    // -- resultsAttribs.xml ----------------------------------------------------

    #[test]
    fn analysis_setup_of_a_new_lss_study() {
        let (registry, face, _, _) = registry_with_faces();
        let mut study = lss(&registry);
        let lc = &mut study.load_cases_mut().items_mut()[0];
        let input = lc
            .loads_mut()
            .create_pressure_load_input(vec![face], 2.5)
            .expect("pressure input");
        lc.loads_mut()
            .add(Some(&input), &registry)
            .expect("pressure load");
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<resultsAttribs clientname=\"cw-simulation\" solverType=\"cw-solver\">\n",
            "  <SimCaseLSS/>\n",
            "  <convergenceSettings>\n",
            "    <convergenceThreshold value=\"20\"/>\n",
            "    <numHrefinements value=\"0\"/>\n",
            "  </convergenceSettings>\n",
            "  <loadCase name=\"LoadCase1\">\n",
            "    <Gravity entities=\"\" acceleration=\"0;0;-981\"/>\n",
            "    <load loadType=\"1\" entities=\"0.1\" loadValue=\"2.5\"/>\n",
            "  </loadCase>\n",
            "  <material bodyRefKey=\"0\"/>\n",
            "</resultsAttribs>\n",
        );
        assert_eq!(write_analysis_setup(&study).expect("setup xml"), expected);
    }

    #[test]
    fn analysis_setup_of_a_thermal_study_has_no_loads() {
        let registry = EntityRegistry::new();
        let study = study_of_type(StudyTypes::ThermalStudyType, &registry);
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<resultsAttribs clientname=\"cw-simulation\" solverType=\"cw-solver\">\n",
            "  <SimCaseThermalSteady/>\n",
            "  <convergenceSettings>\n",
            "    <convergenceThreshold value=\"20\"/>\n",
            "    <numHrefinements value=\"0\"/>\n",
            "  </convergenceSettings>\n",
            "  <loadCase name=\"LoadCase1\"/>\n",
            "</resultsAttribs>\n",
        );
        assert_eq!(write_analysis_setup(&study).expect("setup xml"), expected);
    }

    #[test]
    fn analysis_setup_of_buckling_has_no_convergence_settings() {
        let registry = EntityRegistry::new();
        let study = study_of_type(StudyTypes::StructuralBucklingStudyType, &registry);
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<resultsAttribs clientname=\"cw-simulation\" solverType=\"cw-solver\">\n",
            "  <SimCaseStructuralBuckling/>\n",
            "  <loadCase name=\"LoadCase1\">\n",
            "    <Gravity entities=\"\" acceleration=\"0;0;-981\"/>\n",
            "  </loadCase>\n",
            "</resultsAttribs>\n",
        );
        assert_eq!(write_analysis_setup(&study).expect("setup xml"), expected);
    }

    #[test]
    fn analysis_setup_of_electronics_cooling_has_no_study_tag() {
        let registry = EntityRegistry::new();
        let study = study_of_type(StudyTypes::ElectronicsCoolingStudyType, &registry);
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<resultsAttribs clientname=\"cw-simulation\" solverType=\"cw-solver\">\n",
            "  <loadCase name=\"LoadCase1\">\n",
            "    <Gravity entities=\"\" acceleration=\"0;0;-981\"/>\n",
            "  </loadCase>\n",
            "</resultsAttribs>\n",
        );
        assert_eq!(write_analysis_setup(&study).expect("setup xml"), expected);
    }

    #[test]
    fn analysis_setup_of_an_unknown_study_type_writes_no_case_tag() {
        let registry = EntityRegistry::new();
        let study = study_of_type(StudyTypes::UnknownStudyType, &registry);
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<resultsAttribs clientname=\"cw-simulation\" solverType=\"cw-solver\">\n",
            "  <loadCase name=\"LoadCase1\">\n",
            "    <Gravity entities=\"\" acceleration=\"0;0;-981\"/>\n",
            "  </loadCase>\n",
            "</resultsAttribs>\n",
        );
        assert_eq!(write_analysis_setup(&study).expect("setup xml"), expected);
    }

    #[test]
    fn analysis_setup_of_a_deleted_study_fails() {
        let registry = EntityRegistry::new();
        let mut study = lss(&registry);
        study.mark_deleted();
        let err = write_analysis_setup(&study).unwrap_err();
        assert_eq!(err.code(), ErrorCode::UnderlyingObjectDeleted);
    }

    #[test]
    fn analysis_setup_escapes_the_load_case_name() {
        let registry = EntityRegistry::new();
        let mut study = lss(&registry);
        study.load_cases_mut().items_mut()[0]
            .set_name("A&B <case>")
            .expect("rename");
        let xml = write_analysis_setup(&study).expect("setup xml");
        assert!(xml.contains("<loadCase name=\"A&amp;B &lt;case&gt;\">"));
    }

    #[test]
    fn analysis_setup_writes_the_radiation_load_tag() {
        let (registry, face, _, _) = registry_with_faces();
        let mut study = lss(&registry);
        // The radiation factory always fails (U-2), but `add` validates the
        // radiation kind as a no-op, so a hand-built input reaches the
        // collection and the writer.
        let mut input = LoadInput::new(LoadTypes::RadiationLoadType, owner());
        input.set_entities(vec![face]);
        input.set_emissivity(0.85);
        input.set_ambient_temperature(300.0);
        let lc = &mut study.load_cases_mut().items_mut()[0];
        let load = lc
            .loads_mut()
            .add(Some(&input), &registry)
            .expect("radiation load");
        assert_eq!(load.kind(), LoadTypes::RadiationLoadType);
        let xml = write_analysis_setup(&study).expect("setup xml");
        assert!(xml.contains(
            "    <RadiationLoad entities=\"0.1\" emissivity=\"0.85\" ambientTemperature=\"300\"/>\n"
        ));
    }

    #[test]
    fn analysis_setup_writes_remote_position() {
        let (registry, face, _, _) = registry_with_faces();
        let mut study = lss(&registry);
        let definition = VectorDefinition::create_by_magnitude(500.0, None).expect("definition");
        let lc = &mut study.load_cases_mut().items_mut()[0];
        let mut input = lc
            .loads_mut()
            .create_force_load_input(vec![face], definition)
            .expect("force input");
        input
            .set_remote_position(Some(Vector3::new(1.0, 2.0, 3.0)))
            .expect("remote position");
        lc.loads_mut()
            .add(Some(&input), &registry)
            .expect("force load");
        let xml = write_analysis_setup(&study).expect("setup xml");
        assert!(xml.contains(
            "    <load loadType=\"3\" entities=\"0.1\" loadValue=\"500\" remotePosition=\"1;2;3\"/>\n"
        ));
    }

    #[test]
    fn analysis_setup_includes_suppressed_loads() {
        let (registry, face, _, _) = registry_with_faces();
        let mut study = lss(&registry);
        let lc = &mut study.load_cases_mut().items_mut()[0];
        let input = lc
            .loads_mut()
            .create_pressure_load_input(vec![face], 3.5)
            .expect("pressure input");
        lc.loads_mut()
            .add(Some(&input), &registry)
            .expect("pressure load");
        lc.loads_mut().items_mut()[1]
            .set_suppressed(true)
            .expect("suppress");
        let xml = write_analysis_setup(&study).expect("setup xml");
        assert!(xml.contains("<load loadType=\"1\" entities=\"0.1\" loadValue=\"3.5\"/>"));
    }

    #[test]
    fn analysis_setup_writes_the_material_override() {
        let (registry, _, _, _) = registry_with_faces();
        let mut study = lss(&registry);
        let material = Material::new(
            "Al & Alloy <A>".to_string(),
            "Aluminum".to_string(),
            0.0027,
            70000.0,
            240000.0,
            290000.0,
        );
        study.material_assignments_mut().items_mut()[0]
            .assign_material(Some(&material))
            .expect("assignment");
        let xml = write_analysis_setup(&study).expect("setup xml");
        assert!(xml.contains(
            "  <material bodyRefKey=\"0\" materialInternalName=\"Al &amp; Alloy &lt;A&gt;\" ultimateStrength=\"290000\" yieldStrength=\"240000\" youngsModulus=\"70000\">\n"
        ));
        assert!(xml.contains("    <density value=\"0.0027\"/>"));
    }

    // -- meshSettings.xml ------------------------------------------------------

    #[test]
    fn mesh_settings_of_a_new_lss_study() {
        let registry = EntityRegistry::new();
        let study = lss(&registry);
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<meshSettings meshSizeFraction=\"0.1\" minSizeFraction=\"0.2\" gradingFactor=\"1.5\" keepElementsCurved=\"1\" enablePartBased=\"0\" meshSizeAbsolute=\"1\" maxAspectRatio=\"10\" maxTurnAngle=\"1.0471975512\">\n",
            "  <LocalMeshSettings/>\n",
            "</meshSettings>\n",
        );
        assert_eq!(write_mesh_settings(&study).expect("mesh xml"), expected);
    }

    #[test]
    fn mesh_settings_of_an_unknown_study_type_fail() {
        let registry = EntityRegistry::new();
        let study = study_of_type(StudyTypes::UnknownStudyType, &registry);
        let err = write_mesh_settings(&study).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
    }

    #[test]
    fn mesh_settings_of_a_deleted_study_fail() {
        let registry = EntityRegistry::new();
        let mut study = lss(&registry);
        study.mark_deleted();
        let err = write_mesh_settings(&study).unwrap_err();
        assert_eq!(err.code(), ErrorCode::UnderlyingObjectDeleted);
    }

    #[test]
    fn mesh_settings_write_absolute_local_controls() {
        let (registry, face, _, _) = registry_with_faces();
        let mut study = lss(&registry);
        let mut input = LocalMeshControlInput::new(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            owner(),
        );
        input.set_entities(vec![face]).expect("entities");
        input.set_mesh_size(0.5).expect("mesh size");
        study
            .local_mesh_controls_mut()
            .add(Some(&input), &registry)
            .expect("control");
        let xml = write_mesh_settings(&study).expect("mesh xml");
        assert!(xml.contains(
            "  <LocalMeshSettings>\n    <LocalMeshSetting avgSize=\"0.5\"/>\n  </LocalMeshSettings>\n"
        ));
    }

    #[test]
    fn mesh_settings_filter_and_encode_local_controls() {
        let (registry, face, cyl, _) = registry_with_faces();
        let mut study = lss(&registry);
        let mut first = LocalMeshControlInput::new(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            owner(),
        );
        first.set_entities(vec![face]).expect("entities");
        first.set_mesh_size(0.5).expect("mesh size");
        let mut second = LocalMeshControlInput::new(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            owner(),
        );
        second.set_entities(vec![cyl]).expect("entities");
        second.set_mesh_size(0.75).expect("mesh size");
        let controls = study.local_mesh_controls_mut();
        controls
            .add(Some(&first), &registry)
            .expect("first control");
        controls
            .add(Some(&second), &registry)
            .expect("second control");
        // The second control becomes a legacy multiplier control and is
        // suppressed; suppressed objects are still written.
        controls.items_mut()[1] = LocalMeshControl::from_legacy(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            "MeshRefinement2".to_string(),
            vec![cyl],
            LocalMeshSizeTypes::MultiplierSizeType,
            2.5,
        );
        controls.items_mut()[1]
            .set_suppressed(true)
            .expect("suppress");
        // The first control is deleted and must not be written.
        controls.items_mut()[0].delete_me().expect("delete");
        let xml = write_mesh_settings(&study).expect("mesh xml");
        assert!(xml.contains("<LocalMeshSetting multiplier=\"2.5\"/>"));
        assert!(!xml.contains("avgSize"));
    }

    #[test]
    fn mesh_settings_skip_unknown_size_type_controls() {
        let (registry, face, _, _) = registry_with_faces();
        let mut study = lss(&registry);
        let mut input = LocalMeshControlInput::new(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            owner(),
        );
        input.set_entities(vec![face]).expect("entities");
        input.set_mesh_size(0.5).expect("mesh size");
        study
            .local_mesh_controls_mut()
            .add(Some(&input), &registry)
            .expect("control");
        // A legacy document may hold a control whose size type no longer
        // resolves; the writer skips it.
        study.local_mesh_controls_mut().items_mut()[0] = LocalMeshControl::from_legacy(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            "MeshRefinement1".to_string(),
            vec![face],
            LocalMeshSizeTypes::UnknownLocalMeshSizeType,
            1.0,
        );
        let xml = write_mesh_settings(&study).expect("mesh xml");
        assert!(xml.contains("<LocalMeshSettings/>"));
        assert!(!xml.contains("LocalMeshSetting "));
    }

    // -- modelAttribs.xml ------------------------------------------------------

    #[test]
    fn model_attributes_counts_the_bodies() {
        let (registry, _, _, _) = registry_with_faces();
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<modelAttribs fileGUID=\"GUID-1\" componentCount=\"0\" bodyCount=\"1\">\n",
            "  <bodyInfo>\n",
            "    <body index=\"0\" pointCount=\"0\" curveCount=\"0\" surfaceCount=\"0\" uVCurveCount=\"0\" vertexCount=\"1\" edgeCount=\"0\" faceCount=\"2\"/>\n",
            "  </bodyInfo>\n",
            "  <componentInfo/>\n",
            "  <mappings/>\n",
            "  <solverAttributes/>\n",
            "  <ShellDefinitions/>\n",
            "</modelAttribs>\n",
        );
        assert_eq!(write_model_attributes(&registry, "GUID-1"), expected);
    }

    #[test]
    fn model_attributes_of_an_empty_registry() {
        let registry = EntityRegistry::new();
        let expected = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<modelAttribs fileGUID=\"G\" componentCount=\"0\" bodyCount=\"0\">\n",
            "  <bodyInfo/>\n",
            "  <componentInfo/>\n",
            "  <mappings/>\n",
            "  <solverAttributes/>\n",
            "  <ShellDefinitions/>\n",
            "</modelAttribs>\n",
        );
        assert_eq!(write_model_attributes(&registry, "G"), expected);
    }

    #[test]
    fn model_attributes_escape_the_file_guid() {
        let registry = EntityRegistry::new();
        let xml = write_model_attributes(&registry, "a&b\"c");
        assert!(xml.contains("fileGUID=\"a&amp;b&quot;c\""));
    }
}
