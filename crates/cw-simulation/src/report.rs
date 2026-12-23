//! Report templates and the template engine (§23).
//!
//! The report command assembles a single self-contained HTML report from
//! templates: a classic set and a set for the newer results view.
//!
//! Template language (§23.1): `$$Name$` is replaced by a string; names
//! starting `ns`/`nm`/`nlc` are localized labels, `Img*` and
//! `*ImagePath` are image references relative to the report folder,
//! `Group*` variables expand a child template once per child object
//! (e.g. `GroupLoad` expands the load template once per load) and the
//! rest are data values. Conditional blocks are
//! `<!--iif(FLAG) ...content... iif-->`; blocks nest. `JAVA` turns on
//! the expand/collapse caret images, `OPPOSITE` emits a second image
//! when an opposite-side view exists, and the `*PARAMS` / `*VIEW` flags
//! turn on the parameter table and the selected-entities view of each
//! setup object.
//!
//! Condition pass (§23.5): blocks are found by `<!--iif(` and `iif-->`,
//! nesting is tracked with a stack and the innermost block resolves
//! first. The text between `(` and the next `)` is a comma-separated
//! flag list; an item may start with `not ` (matched without regard to
//! case) which inverts it; the block is kept (markers removed) when any
//! item is true (OR), and removed whole when none is. A flag that cannot
//! be solved counts as false. An opening marker with no later closing
//! marker is a failure; a closing marker without an opening marker is
//! not an error. Flag names are trimmed before exact matching.
//!
//! Flag resolution (§23.5): [`study_flag`] and [`load_case_flag`] answer
//! from the study itself (type, contacts, model) and the report items the
//! user picked; any other name is unsolved and counts as false.
//!
//! Rendering (§23.6, [`render_template`]): conditions first, then the
//! level's localized messages (rescanned after each insertion), then the
//! data values one name at a time (inserted raw, not rescanned).

use crate::enums::{ContactTypes, HealthStatuses, StudyTypes};
use crate::reference::EntityRegistry;
use crate::study::Study;

// ---------------------------------------------------------------------------
// §23.1 variable substitution
// ---------------------------------------------------------------------------

/// What a variable name means (§23.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VariableKind {
    /// Starts `ns`, `nm` or `nlc`: a localized label filled from the
    /// localized string tables.
    LocalizedLabel,
    /// `Img*` or `*ImagePath`: an image file reference, relative to the
    /// report folder.
    Image,
    /// `Group*`: replaced by the concatenated expansion of a child
    /// template, applied once per child object.
    ChildTemplate,
    /// Any other name: a data value.
    DataValue,
}

/// Classify a variable name by the §23.1 rules.
#[must_use]
pub fn classify_variable(name: &str) -> VariableKind {
    if name.starts_with("ns") || name.starts_with("nm") || name.starts_with("nlc") {
        VariableKind::LocalizedLabel
    } else if name.starts_with("Img") || name.ends_with("ImagePath") {
        VariableKind::Image
    } else if name.starts_with("Group") {
        VariableKind::ChildTemplate
    } else {
        VariableKind::DataValue
    }
}

/// Extract the variable names from `text` in order of appearance
/// (§23.1 pattern `\$\$[A-Za-z0-9_]+\$`). A `$$` with an empty name or
/// no closing dollar does not match.
#[must_use]
pub fn extract_variables(text: &str) -> Vec<&str> {
    let bytes = text.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i + 2 < bytes.len() {
        if bytes[i] == b'$' && bytes[i + 1] == b'$' {
            let mut j = i + 2;
            while j < bytes.len() && (bytes[j].is_ascii_alphanumeric() || bytes[j] == b'_') {
                j += 1;
            }
            if j > i + 2 && j < bytes.len() && bytes[j] == b'$' {
                out.push(&text[i + 2..j]);
                i = j + 1;
                continue;
            }
        }
        i += 1;
    }
    out
}

// ---------------------------------------------------------------------------
// §23.1 / §23.5 conditional blocks
// ---------------------------------------------------------------------------

/// The opening and closing markers of a conditional block (§23.1).
pub const IIF_OPEN: &str = "<!--iif(";
pub const IIF_CLOSE: &str = "iif-->";

/// The result of the condition pass (§23.5).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConditionPass {
    /// The processed text: kept blocks with their markers stripped,
    /// removed blocks gone.
    pub text: String,
    /// True when an opening marker has no later closing marker. A
    /// closing marker without an opening marker is not an error.
    pub failed: bool,
}

/// The generic condition pass (the template engine's condition-pass
/// entry, §23.5): blocks are found by the opening and closing markers,
/// nesting is tracked with a stack and the innermost block is resolved
/// first. The text between `(` and the next `)` is a comma-separated
/// list of flag names; an item may start with `not ` (case-insensitive)
/// which inverts it; the block is kept when any item is true (OR). A
/// flag the resolver cannot solve (returns false) counts as false. Flag
/// names are trimmed before exact matching. Kept blocks lose the
/// opening marker with its condition and the closing marker; removed
/// blocks lose everything, markers included. When the condition has no
/// closing `)` (not specified), the condition runs to the close marker and
/// the block content is empty.
#[must_use]
pub fn solve_conditions(text: &str, resolve: impl Fn(&str) -> bool) -> ConditionPass {
    let mut removed: Vec<(usize, usize)> = Vec::new();
    // Stack of open blocks: open-marker start, block-content start and
    // the condition text.
    let mut stack: Vec<(usize, usize, &str)> = Vec::new();
    let mut pos = 0usize;
    let mut failed = false;
    loop {
        let open_off = text[pos..].find(IIF_OPEN);
        let close_off = text[pos..].find(IIF_CLOSE);
        match (open_off, close_off) {
            (None, None) => break,
            (Some(_), None) => {
                // An opening marker with no later closing marker: the
                // pass reports failure. The output is not specified; the
                // text is kept as is.
                failed = true;
                break;
            }
            (None, Some(c)) => {
                resolve_close(pos, c, &mut stack, &mut removed, &resolve);
                pos += c + IIF_CLOSE.len();
            }
            (Some(o), Some(c)) => {
                if o < c {
                    let open_at = pos + o;
                    let cond_start = open_at + IIF_OPEN.len();
                    match text[cond_start..].find(')') {
                        Some(rel) => {
                            let content_start = cond_start + rel + 1;
                            stack.push((
                                open_at,
                                content_start,
                                &text[cond_start..cond_start + rel],
                            ));
                            pos = content_start;
                        }
                        None => {
                            // No closing paren: the condition runs to
                            // the close marker and the content is empty.
                            let close_at = pos + c;
                            stack.push((open_at, close_at, &text[cond_start..close_at]));
                            pos = close_at;
                        }
                    }
                } else {
                    resolve_close(pos, c, &mut stack, &mut removed, &resolve);
                    pos += c + IIF_CLOSE.len();
                }
            }
        }
    }
    removed.sort();
    let mut result = String::with_capacity(text.len());
    let mut i = 0usize;
    for &(start, end) in &removed {
        if start > i {
            result.push_str(&text[i..start]);
        }
        if end > i {
            i = end;
        }
    }
    result.push_str(&text[i..]);
    ConditionPass {
        text: result,
        failed,
    }
}

/// Resolve one closing marker against the innermost open block: kept
/// blocks remove the opening marker with its condition and the closing
/// marker; removed blocks remove everything. A closing marker without
/// an opening marker is not an error and stays in the output (whether
/// it stays is not specified).
fn resolve_close(
    pos: usize,
    close_off: usize,
    stack: &mut Vec<(usize, usize, &str)>,
    removed: &mut Vec<(usize, usize)>,
    resolve: &impl Fn(&str) -> bool,
) {
    let close_at = pos + close_off;
    let close_end = close_at + IIF_CLOSE.len();
    if let Some((open_at, content_start, cond)) = stack.pop() {
        if solve_block_condition(cond, resolve) {
            removed.push((open_at, content_start));
            removed.push((close_at, close_end));
        } else {
            removed.push((open_at, close_end));
        }
    }
}

/// Evaluate one block condition (§23.5): the comma-separated items,
/// each optionally inverted by a `not ` prefix (matched without regard
/// to case), OR-ed together. Names are trimmed before matching.
#[must_use]
pub fn solve_block_condition(cond: &str, resolve: &impl Fn(&str) -> bool) -> bool {
    cond.split(',').any(|item| {
        let t = item.trim();
        if let Some(rest) = t
            .strip_prefix("not ")
            .or_else(|| strip_not_ci(t, "not ".len()))
        {
            !resolve(rest.trim())
        } else {
            resolve(t)
        }
    })
}

/// Case-insensitive prefix strip for the `not ` item prefix (§23.5).
fn strip_not_ci(t: &str, n: usize) -> Option<&str> {
    let head = t.get(..n)?;
    if head.eq_ignore_ascii_case("not ") {
        Some(&t[n..])
    } else {
        None
    }
}

// ---------------------------------------------------------------------------
// §23.2 classic template tree
// ---------------------------------------------------------------------------

/// The root `Main.htm` flags (§23.2).
pub const MAIN_CLASSIC_FLAGS: [&str; 5] = [
    "LOGO",
    "REPORT_PROPERTIES",
    "PROJECT_PROPERTIES",
    "SIMSUMMARY",
    "JAVA",
];

/// The study `Study.htm` flags (§23.2).
pub const STUDY_CLASSIC_FLAGS: [&str; 13] = [
    "SETTINGS",
    "DAMPING",
    "MESH",
    "MESHPARAMS",
    "MESHVIEW",
    "LOCALMESH",
    "MATERIALS",
    "SHELLS",
    "ELEMENTDELETIONS",
    "POINTMASSES",
    "CONTACTS",
    "CONNECTORS",
    "FATIGUECASES",
];

/// The shape-optimization study `TOStudy.htm` flags (§23.2): the same
/// items minus damping, element deletion and convergence, plus
/// `GroupShapeOptimization`.
pub const TO_STUDY_FLAGS: [&str; 7] = [
    "PRESERVEDBOUNDARIES",
    "SYMMETRYPLANES",
    "TOCRITERIA",
    "TOGOALS",
    "RESULTS",
    "RESULTSUMMARY",
    "REACTIONFORCES",
];

/// The fatigue study `FatigueStudy.htm` flags (§23.2).
pub const FATIGUE_STUDY_FLAGS: [&str; 8] = [
    "SETTINGS",
    "OUTOPTIONS",
    "CALCOPTIONS",
    "MATERIALS",
    "LIFEFACTORS",
    "CYCLEHISTORY",
    "RESULTS",
    "RESULTSUMMARY",
];

/// The load-case `LoadCase.htm` flags (§23.2).
pub const LOAD_CASE_CLASSIC_FLAGS: [&str; 5] = [
    "CONSTRAINTS",
    "LOADS",
    "RESULTS",
    "RESULTSUMMARY",
    "REACTIONFORCES",
];

/// The generic containers of §23.2: `Group.htm` (collapsible),
/// `Group1.htm` (bare), `GroupWithTable.htm` and `Table.htm` (wraps
/// `Parameters`).
pub const GENERIC_CONTAINERS: [&str; 4] =
    ["Group.htm", "Group1.htm", "GroupWithTable.htm", "Table.htm"];

// ---------------------------------------------------------------------------
// §23.3 results-view template tree
// ---------------------------------------------------------------------------

/// The results-view `Study.htm` flags (§23.3).
pub const RESULTS_VIEW_STUDY_FLAGS: [&str; 5] =
    ["SETTINGS", "MESH", "MESHPARAMS", "MATERIALS", "CONTACTS"];

/// The results-view `LoadCase.htm` flags (§23.3).
pub const RESULTS_VIEW_LOAD_CASE_FLAGS: [&str; 12] = [
    "CONSTRAINTS",
    "LOADS",
    "GUIDEDRESULTS",
    "RESULTS",
    "RESULTSUMMARY",
    "STATICRESULTSUMMARY",
    "MODALRESULTSUMMARY",
    "BUCKLINGRESULTSUMMARY",
    "REACTIONFORCESDATA",
    "HAS_CONSTRAINTS_DATA",
    "HAS_CONTACTS_DATA",
    "CENTEROFMASS",
];

/// The contact-table type gates of `ContactsTable.htm` (§23.3). The
/// report has no separate Separation table but has `GeneralContact`
/// and `RBE3`, which the public `ContactTypes` enum lacks.
pub const CONTACT_TABLE_GATES: [&str; 7] = [
    "BONDED",
    "SLIDING",
    "GENERALCONTACT",
    "OFFSETBONDED",
    "RBE3",
    "FREECONTACT",
    "ROUGH",
];

/// The results-view content-pane element id of a result inside a load case
/// (§23.3): the ids are built from `ModelID`, `StudyId`, `LoadCaseId`
/// and `ResultId`, e.g. `<ResultId>_<LoadCaseId>_CONTENT`.
#[must_use]
pub fn results_view_content_id(result_id: &str, load_case_id: &str) -> String {
    format!("{result_id}_{load_case_id}_CONTENT")
}

// ---------------------------------------------------------------------------
// §23.4 injection-molding report
// ---------------------------------------------------------------------------

pub const FIM_FLAG_COUNT: usize = 83;

/// The 83 flags of `FIMStudy.htm` in first-occurrence order (§23.4).
pub const FIM_FLAGS: [&str; FIM_FLAG_COUNT] = [
    "JAVA",
    "REPORT_PROPERTIES",
    "PROJECT_PROPERTIES",
    "STUDY_SETUP",
    "TARGET_BODY",
    "MATERIAL",
    "INJECTION_LOCATIONS",
    "AESTHETIC_FACES",
    "PROCESS_SETTINGS",
    "MOLDING_PROCESS",
    "GEOMETRY",
    "MACHINE_SETUP",
    "FILLING",
    "PACKING_COOLING",
    "FINAL_PART_SHAPE",
    "GUIDED_RESULTS",
    "FILL",
    "VISUAL_DEFECTS",
    "WARPAGE",
    "IM_RESULTS",
    "FILL_ANIMATION",
    "FILL_CONFIDENCE",
    "QUALITY_PREDICTION",
    "INJECTION_PRESSURE",
    "FLOW_FRONT_TEMPERATURE",
    "AVERAGE_TEMPERATURE",
    "TIME_TO_EJECT_TEMPERATURE",
    "SHRINKAGE_EJECTION",
    "SOLIDIFIED_PLASTIC_END_OF_FILL",
    "SOLIDIFIED_PLASTIC_EJECTION",
    "AIR_TRAPS",
    "WELD_LINES",
    "FILLED_FROM_INJECTION_LOCATION",
    "SINK_MARK_DEPTH_THRESHOLD",
    "SINK_MARK_DEPTH_ESTIMATE",
    "SINK_MARK_DEPTH_VISUALIZATION",
    "DEFLECTION_ALL_EFFECTS",
    "WARPAGE_TOLERANCE",
    "FLATNESS_INDICATOR",
    "LOGO",
    "SIMSUMMARY",
    "RESULT_OUT_OF_DATE",
    "FILL_IMAGE",
    "FILL_TEXT",
    "ADVICES",
    "VISUAL_DEFECTS_IMAGE",
    "VISUAL_DEFECTS_TEXT",
    "WARPAGE_IMAGE",
    "WARPAGE_TEXT",
    "FILL_ANIMATION_IMAGE",
    "FILL_ANIMATION_TEXT",
    "QUALITY_PREDICTION_IMAGE",
    "QUALITY_PREDICTION_TEXT",
    "INJECTION_PRESSURE_IMAGE",
    "INJECTION_PRESSURE_TEXT",
    "FLOW_FRONT_TEMPERATURE_IMAGE",
    "FLOW_FRONT_TEMPERATURE_TEXT",
    "AVERAGE_TEMPERATURE_IMAGE",
    "AVERAGE_TEMPERATURE_TEXT",
    "TIME_TO_EJECT_TEMPERATURE_IMAGE",
    "TIME_TO_EJECT_TEMPERATURE_TEXT",
    "SHRINKAGE_EJECTION_IMAGE",
    "SHRINKAGE_EJECTION_TEXT",
    "SOLIDIFIED_PLASTIC_END_OF_FILL_IMAGE",
    "SOLIDIFIED_PLASTIC_END_OF_FILL_TEXT",
    "SOLIDIFIED_PLASTIC_EJECTION_IMAGE",
    "SOLIDIFIED_PLASTIC_EJECTION_TEXT",
    "AIR_TRAPS_IMAGE",
    "AIR_TRAPS_TEXT",
    "WELD_LINES_IMAGE",
    "WELD_LINES_TEXT",
    "FILLED_FROM_INJECTION_LOCATION_IMAGE",
    "FILLED_FROM_INJECTION_LOCATION_TEXT",
    "SINK_MARK_DEPTH_THRESHOLD_IMAGE",
    "SINK_MARK_DEPTH_THRESHOLD_TEXT",
    "SINK_MARK_DEPTH_ESTIMATE_IMAGE",
    "SINK_MARK_DEPTH_ESTIMATE_TEXT",
    "SINK_MARK_DEPTH_VISUALIZATION_IMAGE",
    "SINK_MARK_DEPTH_VISUALIZATION_TEXT",
    "DEFLECTION_ALL_EFFECTS_IMAGE",
    "DEFLECTION_ALL_EFFECTS_TEXT",
    "FLATNESS_INDICATOR_IMAGE",
    "FLATNESS_INDICATOR_TEXT",
];

/// The exceptions to the per-result flag rule (§23.4): the
/// fill-confidence block (gated by `FILL_CONFIDENCE`) reuses the
/// guided-results flags `FILL_IMAGE` / `FILL_TEXT`, and the warpage-
/// tolerance block (gated by `WARPAGE_TOLERANCE`) reuses `WARPAGE_IMAGE`
/// / `WARPAGE_TEXT`; there are no `FILL_CONFIDENCE_IMAGE` or
/// `WARPAGE_TOLERANCE_IMAGE` flags.
pub const FIM_REUSED_IMAGE_FLAGS: [&str; 4] =
    ["FILL_IMAGE", "FILL_TEXT", "WARPAGE_IMAGE", "WARPAGE_TEXT"];
pub const FIM_ABSENT_FLAGS: [&str; 2] = ["FILL_CONFIDENCE_IMAGE", "WARPAGE_TOLERANCE_IMAGE"];

/// Every `*_TEXT` branch except `FLATNESS_INDICATOR_TEXT` (which emits
/// `nsFlatnessNotAvailable`) emits the localized "result unavailable"
/// label `nsResultUnavailable` (§23.4).
pub const FIM_FLATNESS_FALLBACK_KEY: &str = "nsFlatnessNotAvailable";
pub const FIM_RESULT_UNAVAILABLE_KEY: &str = "nsResultUnavailable";

/// The environmental indicators come from material.json Tcodes 1930
/// (recycle) and 1931 (energy) (§23.4).
pub const FIM_RECYCLE_TCODE: u32 = 1930;
pub const FIM_ENERGY_TCODE: u32 = 1931;

// ---------------------------------------------------------------------------
// §23.3 contact rows
// ---------------------------------------------------------------------------

/// The contact table a contact's row goes to (§23.3).
#[must_use]
pub const fn contact_table_slot(kind: ContactTypes) -> Option<&'static str> {
    match kind {
        ContactTypes::BondedContactType => Some("Bonded"),
        ContactTypes::OffsetBondedContactType => Some("OffsetBonded"),
        ContactTypes::SeparationContactType => Some("GeneralContact"),
        ContactTypes::SlidingContactType => Some("Sliding"),
        ContactTypes::RoughContactType => Some("Rough"),
        ContactTypes::FreeContactType => Some("FreeContact"),
        ContactTypes::UnknownContactType => None,
    }
}

/// Whether a contact gets a row: only up-to-date contacts and contacts with
/// some lost references are listed (§23.3).
#[must_use]
pub const fn contact_gets_row(health: HealthStatuses) -> bool {
    matches!(
        health,
        HealthStatuses::UpToDateHealthStatus | HealthStatuses::LostReferenceHealthStatus
    )
}

/// The four cell widths of a contact row, in percent (§23.3): name,
/// penetration type and the two body/entity cells.
pub const CONTACT_CELL_WIDTHS: [u8; 4] = [15, 15, 35, 20];

// ---------------------------------------------------------------------------
// §23.5 flags
// ---------------------------------------------------------------------------

/// The main-template flags (§23.5): `JAVA` is the report request's
/// interactive-script switch; `LOGO` and `SIMSUMMARY` are set when the
/// request's logo and summary are not empty; `REPORT_PROPERTIES` and
/// `PROJECT_PROPERTIES` when their property lists are not empty. Any other
/// name is unsolved (`None`).
#[must_use]
pub fn root_template_flag(
    flag: &str,
    java: bool,
    logo_nonempty: bool,
    simsummary_nonempty: bool,
    report_properties_nonempty: bool,
    project_properties_nonempty: bool,
) -> Option<bool> {
    match flag {
        "JAVA" => Some(java),
        "LOGO" => Some(logo_nonempty),
        "SIMSUMMARY" => Some(simsummary_nonempty),
        "REPORT_PROPERTIES" => Some(report_properties_nonempty),
        "PROJECT_PROPERTIES" => Some(project_properties_nonempty),
        _ => None,
    }
}

/// The items the user picked for the report (the report options of one
/// study). Each item turns on the template flag of the same name.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools)]
pub struct ReportItems {
    /// `SETTINGS`.
    pub settings: bool,
    /// `MESH`.
    pub mesh: bool,
    /// `MESHPARAMS`.
    pub mesh_params: bool,
    /// `MESHVIEW`.
    pub mesh_view: bool,
    /// `LOCALMESH`.
    pub local_mesh: bool,
    /// `LOCALMESHPARAMS`.
    pub local_mesh_params: bool,
    /// `LOCALMESHVIEW`.
    pub local_mesh_view: bool,
    /// `MATERIALS`.
    pub materials: bool,
    /// `SHELLS`.
    pub shells: bool,
    /// `ELEMENTDELETIONS`.
    pub element_deletions: bool,
    /// `POINTMASSES`.
    pub point_masses: bool,
    /// `POINTMASSPARAMS`.
    pub point_mass_params: bool,
    /// `POINTMASSVIEW`.
    pub point_mass_view: bool,
    /// `CONTACTS`.
    pub contacts: bool,
    /// `CONTACTSVIEW`.
    pub contacts_view: bool,
    /// `CONNECTORS`.
    pub connectors: bool,
    /// `CONNECTORSPARAMS`.
    pub connectors_params: bool,
    /// `CONNECTORSVIEW`.
    pub connectors_view: bool,
    /// `LOADS`.
    pub loads: bool,
    /// `LOADSPARAMS`.
    pub loads_params: bool,
    /// `LOADSVIEW`.
    pub loads_view: bool,
    /// `CONSTRAINTS`.
    pub constraints: bool,
    /// `CONSTRAINTSPARAMS`.
    pub constraints_params: bool,
    /// `CONSTRAINTSVIEW`.
    pub constraints_view: bool,
    /// `RESULTS`.
    pub results: bool,
    /// `REACTIONFORCES`.
    pub reaction_forces: bool,
    /// `RESULTSUMMARY` (and the per-type summaries).
    pub result_summary: bool,
    /// `PRESERVEDBOUNDARIES`.
    pub preserved_boundaries: bool,
    /// `SYMMETRYPLANES`.
    pub symmetry_planes: bool,
    /// `SYMMETRYPLANEPARAMS`.
    pub symmetry_plane_params: bool,
    /// `SYMMETRYPLANEVIEW`.
    pub symmetry_plane_view: bool,
    /// `TOCRITERIA`.
    pub shape_criteria: bool,
    /// `TOGOALS`.
    pub shape_goals: bool,
    /// `GUIDEDRESULTS`.
    pub guided_results: bool,
    /// `CENTEROFMASS`.
    pub center_of_mass: bool,
}

/// A study-template flag (§23.5): the study type flags, the contact-type
/// flags (any live contact of that type), the report items, `PART` (the
/// model is not an assembly) and `DAMPING` (explicit dynamics only, which
/// the port does not have). Fatigue and shape-optimisation flags are false:
/// the port has neither study type. Any other name is unsolved (`None`).
#[must_use]
pub fn study_flag(
    flag: &str,
    study: &Study,
    registry: &EntityRegistry,
    items: &ReportItems,
) -> Option<bool> {
    let t = study.study_type();
    let has_contact = |kind: ContactTypes| study.contacts().items().any(|c| c.kind() == kind);
    Some(match flag {
        "LSS" => t == StudyTypes::LinearStaticStressStudyType,
        "THERMAL" => t == StudyTypes::ThermalStudyType,
        "MODAL" => t == StudyTypes::ModalFrequenciesStudyType,
        "BUCKLING" => t == StudyTypes::StructuralBucklingStudyType,
        "THERMALSTRESS" => t == StudyTypes::ThermalStressStudyType,
        "FATIGUE" | "TOPOLOGY" | "FATIGUECASES" | "OUTOPTIONS" | "CALCOPTIONS" | "LIFEFACTORS"
        | "CYCLEHISTORY" | "DAMPING" | "RBE3" => false,
        "BONDED" => has_contact(ContactTypes::BondedContactType),
        "OFFSETBONDED" => has_contact(ContactTypes::OffsetBondedContactType),
        "GENERALCONTACT" => has_contact(ContactTypes::SeparationContactType),
        "SLIDING" => has_contact(ContactTypes::SlidingContactType),
        "ROUGH" => has_contact(ContactTypes::RoughContactType),
        "FREECONTACT" => has_contact(ContactTypes::FreeContactType),
        "PART" => !registry.is_assembly_model(study.model()),
        "SETTINGS" => items.settings,
        "MESH" => items.mesh,
        "MESHPARAMS" => items.mesh_params,
        "MESHVIEW" => items.mesh_view,
        "LOCALMESH" => items.local_mesh,
        "LOCALMESHPARAMS" => items.local_mesh_params,
        "LOCALMESHVIEW" => items.local_mesh_view,
        "MATERIALS" => items.materials,
        "SHELLS" => items.shells,
        "ELEMENTDELETIONS" => items.element_deletions,
        "POINTMASSES" => items.point_masses,
        "POINTMASSPARAMS" => items.point_mass_params,
        "POINTMASSVIEW" => items.point_mass_view,
        "CONTACTS" => items.contacts,
        "CONTACTSVIEW" => items.contacts_view,
        "CONNECTORS" => items.connectors,
        "CONNECTORSPARAMS" => items.connectors_params,
        "CONNECTORSVIEW" => items.connectors_view,
        _ => return None,
    })
}

/// Whether reaction-force data (a JSON array) holds at least one record
/// whose `entityType` is exactly `entity_type`. Unreadable data is false.
#[must_use]
pub fn reaction_data_has(data: Option<&str>, entity_type: &str) -> bool {
    let Some(Ok(parsed)) = data.map(crate::json::parse) else {
        return false;
    };
    parsed.as_array().is_some_and(|records| {
        records.iter().any(|r| {
            r.get("entityType")
                .and_then(crate::json::Json::text)
                .is_some_and(|t| t == entity_type)
        })
    })
}

/// A load-case-template flag (§23.5): the report items, the per-type result
/// summaries, and the reaction-force data flags. `reaction_data` is the
/// load case's reaction-force data when it could be loaded. Any other name
/// is unsolved (`None`).
#[must_use]
pub fn load_case_flag(
    flag: &str,
    study: &Study,
    items: &ReportItems,
    reaction_data: Option<&str>,
) -> Option<bool> {
    let t = study.study_type();
    Some(match flag {
        "LOADS" => items.loads,
        "LOADSPARAMS" => items.loads_params,
        "LOADSVIEW" => items.loads_view,
        "CONSTRAINTS" => items.constraints,
        "CONSTRAINTSPARAMS" => items.constraints_params,
        "CONSTRAINTSVIEW" => items.constraints_view,
        "RESULTS" => items.results,
        "REACTIONFORCES" => items.reaction_forces,
        "RESULTSUMMARY" | "STATICRESULTSUMMARY" => items.result_summary,
        "MODALRESULTSUMMARY" => items.result_summary && t == StudyTypes::ModalFrequenciesStudyType,
        "BUCKLINGRESULTSUMMARY" => {
            items.result_summary && t == StudyTypes::StructuralBucklingStudyType
        }
        "PRESERVEDBOUNDARIES" => items.preserved_boundaries,
        "SYMMETRYPLANES" => items.symmetry_planes,
        "SYMMETRYPLANEPARAMS" => items.symmetry_plane_params,
        "SYMMETRYPLANEVIEW" => items.symmetry_plane_view,
        "TOCRITERIA" => items.shape_criteria,
        "TOGOALS" => items.shape_goals,
        "GUIDEDRESULTS" => items.guided_results,
        "CENTEROFMASS" => items.center_of_mass,
        "REACTIONFORCESDATA" => items.reaction_forces && reaction_data.is_some(),
        "HAS_CONSTRAINTS_DATA" => reaction_data_has(reaction_data, "Constraint"),
        "HAS_CONTACTS_DATA" => reaction_data_has(reaction_data, "Contact"),
        _ => return None,
    })
}

// ---------------------------------------------------------------------------
// §23.6 message and data replacement
// ---------------------------------------------------------------------------

/// The message prefixes of the three template levels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TemplateLevel {
    /// The main template (`nm`).
    Main,
    /// A study template (`ns`).
    Study,
    /// A load-case template (`nlc`).
    LoadCase,
}

impl TemplateLevel {
    /// The message prefix of the level.
    #[must_use]
    pub const fn prefix(self) -> &'static str {
        match self {
            Self::Main => "nm",
            Self::Study => "ns",
            Self::LoadCase => "nlc",
        }
    }
}

/// The most replacements one message pass makes; a message that contains
/// its own token would otherwise never end.
pub const MESSAGE_REPLACEMENT_LIMIT: usize = 100_000;

/// Replaces the localized messages of one template level: every
/// `$$<prefix>Id$` becomes the message for `<prefix>Id`. The scan resumes at
/// the start of the inserted text, so a message may itself contain tokens. A
/// token without its closing `$` ends the pass and leaves the rest as it is.
/// In the main template an unknown id is replaced by the id itself; on the
/// other levels by nothing.
#[must_use]
pub fn replace_messages(
    text: &str,
    level: TemplateLevel,
    message: impl Fn(&str) -> Option<String>,
) -> String {
    let marker = format!("$${}", level.prefix());
    let mut out = text.to_owned();
    let mut from = 0;
    for _ in 0..MESSAGE_REPLACEMENT_LIMIT {
        let Some(found) = out[from..].find(&marker) else {
            break;
        };
        let start = from + found;
        let id_start = start + 2;
        let Some(len) = out[id_start..].find('$') else {
            break;
        };
        let id = out[id_start..id_start + len].to_owned();
        let replacement = match message(&id) {
            Some(text) => text,
            None if level == TemplateLevel::Main => id.clone(),
            None => String::new(),
        };
        out.replace_range(start..=id_start + len, &replacement);
        from = start;
    }
    out
}

/// Replaces every `$$name$` with `value`, inserted as it is (no escaping);
/// the scan resumes after the inserted value.
#[must_use]
pub fn replace_data(text: &str, name: &str, value: &str) -> String {
    let token = format!("$${name}$");
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(at) = rest.find(&token) {
        out.push_str(&rest[..at]);
        out.push_str(value);
        rest = &rest[at + token.len()..];
    }
    out.push_str(rest);
    out
}

/// Renders one template (§23.6): conditions first, then the level's
/// messages, then the data values one name at a time in the given order.
///
/// # Errors
/// Fails when a condition block is not closed.
pub fn render_template(
    template: &str,
    level: TemplateLevel,
    flag: impl Fn(&str) -> bool,
    message: impl Fn(&str) -> Option<String>,
    data: &[(&str, String)],
) -> Result<String, String> {
    let pass = solve_conditions(template, flag);
    if pass.failed {
        return Err("a condition block is not closed".to_owned());
    }
    let mut text = replace_messages(&pass.text, level, message);
    for (name, value) in data {
        text = replace_data(&text, name, value);
    }
    Ok(text)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn variable_extraction_matches_the_pattern() {
        let text = "Name: $$ModelName$$, label $$nsLoadCaseName$$, \
                    image $$ImgCarret$$, group $$GroupLoad$$, path $$OppositeImagePath$$.";
        assert_eq!(
            extract_variables(text),
            [
                "ModelName",
                "nsLoadCaseName",
                "ImgCarret",
                "GroupLoad",
                "OppositeImagePath"
            ]
        );
        // Empty name and missing closing dollar do not match.
        assert!(extract_variables("$$$$").is_empty());
        assert!(extract_variables("$$Unclosed").is_empty());
        assert_eq!(extract_variables("$$A$ and $$B$"), ["A", "B"]);
        // Underscores and digits are name characters.
        assert_eq!(extract_variables("$$ReportItem_1$"), ["ReportItem_1"]);
    }

    #[test]
    fn variable_classification() {
        assert_eq!(
            classify_variable("nsLoadCaseName"),
            VariableKind::LocalizedLabel
        );
        assert_eq!(classify_variable("nmTitle"), VariableKind::LocalizedLabel);
        assert_eq!(classify_variable("nlcNote"), VariableKind::LocalizedLabel);
        assert_eq!(classify_variable("ImgCarret"), VariableKind::Image);
        assert_eq!(classify_variable("OppositeImagePath"), VariableKind::Image);
        assert_eq!(classify_variable("GroupLoad"), VariableKind::ChildTemplate);
        assert_eq!(classify_variable("ModelName"), VariableKind::DataValue);
    }

    #[test]
    fn condition_pass_keeps_and_removes() {
        // Single flag: kept with markers stripped, removed whole.
        let keep = solve_conditions("A<!--iif(FOO)Biif-->C", |_| true);
        assert_eq!(keep.text, "ABC");
        assert!(!keep.failed);
        let drop = solve_conditions("A<!--iif(FOO)Biif-->C", |_| false);
        assert_eq!(drop.text, "AC");
        // A flag the helper cannot solve counts as false.
        let unknown = solve_conditions("<!--iif(NOPE)Xiif-->Y", |name| name == "OTHER");
        assert_eq!(unknown.text, "Y");
    }

    #[test]
    fn condition_pass_comma_or_and_not() {
        // OR over comma-separated items.
        let resolve = |name: &str| name == "B";
        assert_eq!(solve_conditions("<!--iif(A,B)Xiif-->Y", resolve).text, "XY");
        assert_eq!(solve_conditions("<!--iif(C,D)Xiif-->Y", resolve).text, "Y");
        // `not ` inverts an item; matched without regard to case.
        assert_eq!(
            solve_conditions("<!--iif(not A)Xiif-->Y", resolve).text,
            "XY"
        );
        assert_eq!(
            solve_conditions("<!--iif(NOT A)Xiif-->Y", resolve).text,
            "XY"
        );
        assert_eq!(
            solve_conditions("<!--iif(not B)Xiif-->Y", resolve).text,
            "Y"
        );
        // Names are trimmed before exact matching.
        assert_eq!(
            solve_conditions("<!--iif( A )Xiif-->Y", |n| n == "A").text,
            "XY"
        );
    }

    #[test]
    fn condition_pass_nesting_innermost_first() {
        let both = solve_conditions("A<!--iif(OUT)B<!--iif(IN)Ciif-->Diif-->E", |n| {
            n == "OUT" || n == "IN"
        });
        assert_eq!(both.text, "ABCDE");
        let outer_only =
            solve_conditions("A<!--iif(OUT)B<!--iif(IN)Ciif-->Diif-->E", |n| n == "OUT");
        // Inner block removed whole inside the kept outer block.
        assert_eq!(outer_only.text, "ABDE");
        let outer_off = solve_conditions("A<!--iif(OUT)B<!--iif(IN)Ciif-->Diif-->E", |n| n == "IN");
        // The whole outer block is removed, inner included.
        assert_eq!(outer_off.text, "AE");
    }

    #[test]
    fn condition_pass_marker_edge_cases() {
        // An opening marker with no later closing marker: failure.
        let unclosed = solve_conditions("A<!--iif(FOO)B", |_| true);
        assert!(unclosed.failed);
        // A closing marker without an opening marker is not an error.
        let stray = solve_conditions("A iif--> B", |_| true);
        assert!(!stray.failed);
        assert!(stray.text.contains("iif-->"));
        // Unclosed condition (no closing paren, not specified): the
        // condition runs to the close marker and the content is empty.
        let malformed = solve_conditions("<!--iif(FOO X iif-->Y", |_| true);
        assert!(!malformed.failed);
        assert_eq!(malformed.text, "Y");
    }

    #[test]
    fn classic_template_flag_sets() {
        assert_eq!(MAIN_CLASSIC_FLAGS.len(), 5);
        assert!(MAIN_CLASSIC_FLAGS.contains(&"JAVA"));
        assert!(MAIN_CLASSIC_FLAGS.contains(&"SIMSUMMARY"));
        assert_eq!(STUDY_CLASSIC_FLAGS.len(), 13);
        assert!(STUDY_CLASSIC_FLAGS.contains(&"FATIGUECASES"));
        assert!(STUDY_CLASSIC_FLAGS.contains(&"ELEMENTDELETIONS"));
        assert_eq!(TO_STUDY_FLAGS.len(), 7);
        assert!(TO_STUDY_FLAGS.contains(&"TOGOALS"));
        assert_eq!(FATIGUE_STUDY_FLAGS.len(), 8);
        assert!(FATIGUE_STUDY_FLAGS.contains(&"CYCLEHISTORY"));
        assert_eq!(LOAD_CASE_CLASSIC_FLAGS.len(), 5);
        assert_eq!(GENERIC_CONTAINERS.len(), 4);
    }

    #[test]
    fn results_view_flag_sets_and_ids() {
        assert_eq!(RESULTS_VIEW_STUDY_FLAGS.len(), 5);
        assert_eq!(RESULTS_VIEW_LOAD_CASE_FLAGS.len(), 12);
        assert!(RESULTS_VIEW_LOAD_CASE_FLAGS.contains(&"CENTEROFMASS"));
        assert!(RESULTS_VIEW_LOAD_CASE_FLAGS.contains(&"GUIDEDRESULTS"));
        assert_eq!(CONTACT_TABLE_GATES.len(), 7);
        // Element ids are built from the four id variables.
        assert_eq!(results_view_content_id("R1", "LC2"), "R1_LC2_CONTENT");
        assert_eq!(
            results_view_content_id("res_7", "case_3"),
            "res_7_case_3_CONTENT"
        );
    }

    #[test]
    fn fim_flag_list() {
        assert_eq!(FIM_FLAGS.len(), FIM_FLAG_COUNT);
        assert_eq!(FIM_FLAGS.len(), 83);
        // Distinct, in first-occurrence order: the first flag is JAVA and
        // the paired results come last.
        assert_eq!(FIM_FLAGS[0], "JAVA");
        assert_eq!(FIM_FLAGS[82], "FLATNESS_INDICATOR_TEXT");
        let mut sorted = FIM_FLAGS.to_vec();
        sorted.sort();
        sorted.dedup();
        assert_eq!(sorted.len(), 83);
        // The reused and absent flags.
        assert!(FIM_FLAGS.contains(&"FILL_IMAGE"));
        assert!(FIM_FLAGS.contains(&"WARPAGE_TEXT"));
        assert!(!FIM_FLAGS.contains(&"FILL_CONFIDENCE_IMAGE"));
        assert!(!FIM_FLAGS.contains(&"WARPAGE_TOLERANCE_IMAGE"));
        assert_eq!(FIM_RECYCLE_TCODE, 1930);
        assert_eq!(FIM_ENERGY_TCODE, 1931);
        assert_eq!(FIM_FLATNESS_FALLBACK_KEY, "nsFlatnessNotAvailable");
        assert_eq!(FIM_RESULT_UNAVAILABLE_KEY, "nsResultUnavailable");
    }

    #[test]
    fn root_template_flag_rules() {
        assert_eq!(
            root_template_flag("JAVA", true, false, false, false, false),
            Some(true)
        );
        assert_eq!(
            root_template_flag("LOGO", false, true, false, false, false),
            Some(true)
        );
        assert_eq!(
            root_template_flag("SIMSUMMARY", false, false, true, false, false),
            Some(true)
        );
        assert_eq!(
            root_template_flag("REPORT_PROPERTIES", false, false, false, true, false),
            Some(true)
        );
        assert_eq!(
            root_template_flag("PROJECT_PROPERTIES", false, false, false, false, true),
            Some(true)
        );
        // Any other name is unsolved.
        assert_eq!(
            root_template_flag("FOO", true, true, true, true, true),
            None
        );
    }

    #[test]
    fn contact_rows_route_by_type_and_health() {
        assert_eq!(
            contact_table_slot(ContactTypes::SeparationContactType),
            Some("GeneralContact")
        );
        assert_eq!(contact_table_slot(ContactTypes::UnknownContactType), None);
        assert!(contact_gets_row(HealthStatuses::LostReferenceHealthStatus));
        assert!(!contact_gets_row(HealthStatuses::InvalidHealthStatus));
    }

    #[test]
    fn messages_are_rescanned_and_data_is_not() {
        let lookup = |id: &str| match id {
            "nmTitle" => Some("Report $$nmSub$".to_owned()),
            "nmSub" => Some("one".to_owned()),
            _ => None,
        };
        // The inserted message is scanned again; an unknown id in the main
        // template becomes the id itself.
        assert_eq!(
            replace_messages("<$$nmTitle$|$$nmMissing$>", TemplateLevel::Main, lookup),
            "<Report one|nmMissing>"
        );
        // On other levels an unknown id disappears; other prefixes stay.
        assert_eq!(
            replace_messages("[$$nsGone$][$$nmTitle$]", TemplateLevel::Study, lookup),
            "[][$$nmTitle$]"
        );
        // A token without its closing dollar ends the pass.
        assert_eq!(
            replace_messages("$$nmSub$ $$nmSub", TemplateLevel::Main, lookup),
            "one $$nmSub"
        );
        // Data is inserted raw and not rescanned.
        assert_eq!(
            replace_data("$$A$-$$A$-$$B$", "A", "<$$B$>"),
            "<$$B$>-<$$B$>-$$B$"
        );
    }

    #[test]
    fn rendering_runs_conditions_then_messages_then_data() {
        let text = render_template(
            "<!--iif(SHOW)$$nsLabel$: $$Value$iif--><!--iif(HIDE)x iif-->",
            TemplateLevel::Study,
            |f| f == "SHOW",
            |id| (id == "nsLabel").then(|| "Mass".to_owned()),
            &[("Value", "3 kg".to_owned())],
        )
        .unwrap();
        assert_eq!(text, "Mass: 3 kg");
        assert!(
            render_template(
                "<!--iif(SHOW) open",
                TemplateLevel::Main,
                |_| true,
                |_| None,
                &[]
            )
            .is_err()
        );
    }

    #[test]
    fn flags_follow_the_study() {
        use crate::constraints::OwnerId;
        let mut r = EntityRegistry::new();
        let body = r.add_body();
        let a = r
            .add_face_with_surface(body, crate::reference::FaceSurface::Planar)
            .unwrap();
        let other = r.add_body();
        let b = r
            .add_face_with_surface(other, crate::reference::FaceSurface::Planar)
            .unwrap();
        let mut s = Study::new(
            1,
            StudyTypes::ModalFrequenciesStudyType,
            None,
            1,
            OwnerId(7),
            0,
            &r,
        )
        .unwrap();
        let items = ReportItems {
            contacts: true,
            result_summary: true,
            ..ReportItems::default()
        };
        assert_eq!(study_flag("MODAL", &s, &r, &items), Some(true));
        assert_eq!(study_flag("LSS", &s, &r, &items), Some(false));
        assert_eq!(study_flag("CONTACTS", &s, &r, &items), Some(true));
        assert_eq!(study_flag("BONDED", &s, &r, &items), Some(false));
        assert_eq!(study_flag("PART", &s, &r, &items), Some(true));
        assert_eq!(study_flag("NOSUCHFLAG", &s, &r, &items), None);
        let contacts = s.contacts_mut();
        let mut input = contacts.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![a], &r).unwrap();
        input.set_secondary_entities(vec![b], &r).unwrap();
        contacts.add(&input, &r).unwrap();
        assert_eq!(study_flag("BONDED", &s, &r, &items), Some(true));
        assert_eq!(
            load_case_flag("MODALRESULTSUMMARY", &s, &items, None),
            Some(true)
        );
        assert_eq!(
            load_case_flag("BUCKLINGRESULTSUMMARY", &s, &items, None),
            Some(false)
        );
        let data = r#"[{"entityType":"Contact","id":3}]"#;
        assert_eq!(
            load_case_flag("HAS_CONTACTS_DATA", &s, &items, Some(data)),
            Some(true)
        );
        assert_eq!(
            load_case_flag("HAS_CONSTRAINTS_DATA", &s, &items, Some(data)),
            Some(false)
        );
        assert_eq!(
            load_case_flag("HAS_CONTACTS_DATA", &s, &items, Some("not json")),
            Some(false)
        );
    }
}
