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
//! Flag resolution (§23.5): the study level first asks the generic
//! rules; otherwise the flag name is matched against the case-type and
//! attribute tables below; any other name is unsolved. The load-case
//! level adds nothing and forwards.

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
/// closing `)` (not traced), the condition runs to the close marker and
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
                // pass reports failure. The output is not traced; the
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
/// it stays is not traced).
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

/// The report table slot a server key routes to (§23.3); `None` for any
/// other key (no row).
#[must_use]
pub fn route_table_slot(server_key: &str) -> Option<&'static str> {
    match server_key {
        "SimBonded" => Some("Bonded"),
        "SimOffsetBonded" => Some("OffsetBonded"),
        "SimGeneral" => Some("GeneralContact"),
        "SimSliding" => Some("Sliding"),
        "SimRough" => Some("Rough"),
        "SimFreeContact" => Some("FreeContact"),
        "SimRBE3" => Some("RBE3"),
        _ => None,
    }
}

/// The health statuses for which the contact filler emits a row (§23.3).
pub const CONTACT_ROW_HEALTH_STATUSES: [u8; 2] = [1, 5];

/// The four cell width styles of a contact row, in percent (§23.3):
/// name, penetration type and the two body/entity cells.
pub const CONTACT_CELL_WIDTHS: [u8; 4] = [15, 15, 35, 20];

/// The manual-contact name prefix key and the two penetration-type keys
/// (§23.3). The exact split of the body/entity names between the two
/// cells needs a captured report.
pub const CONTACT_MANUAL_PREFIX_KEY: &str = "SimContactManualPrefix";
pub const PENETRATION_TYPE_KEYS: [&str; 2] = [
    "SimSymmetricPenetrationType",
    "SimUnsymmetricPenetrationType",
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
// §23.5 producer split and flag logic
// ---------------------------------------------------------------------------

/// The study case-type flag table (§23.5): flag name and the case-type
/// key it is set when.
pub const STUDY_CASE_TYPE_FLAGS: [(&str, &str); 7] = [
    ("LSS", "SimCaseLSS"),
    ("THERMAL", "SimCaseThermalSteady"),
    ("MODAL", "SimCaseModalFrequencies"),
    ("BUCKLING", "SimCaseStructuralBuckling"),
    ("THERMALSTRESS", "SimCaseThermalStress"),
    ("FATIGUE", "SimCaseFatigue"),
    ("TOPOLOGY", "SimCaseTopOpt"),
];

/// The study XML-attribute flag table (§23.5): flag name and the study
/// XML node attribute it is set when.
pub const STUDY_XML_ATTRIBUTE_FLAGS: [(&str, &str); 5] = [
    ("FATIGUECASES", "SimFatigueCases"),
    ("OUTOPTIONS", "SimOutputOptions"),
    ("CALCOPTIONS", "SimCalculationOptions"),
    ("LIFEFACTORS", "SimFatigueLifeFactors"),
    ("CYCLEHISTORY", "SimFatigueCycleHistory"),
];

/// The study-level flag logic (§23.5): the base class is asked first and
/// settles the flag when it can; otherwise the normalized flag name is
/// matched against the case-type and attribute tables. Any other name
/// goes to the generic solve condition; when that cannot solve it
/// either, the flag is cleared and the call reports failure (`None`).
/// The load-case class adds nothing and forwards.
#[must_use]
pub fn study_on_solve_condition(
    flag: &str,
    case_type_key: &str,
    node_has_attribute: impl Fn(&str) -> bool,
) -> Option<bool> {
    for (name, key) in STUDY_CASE_TYPE_FLAGS {
        if flag == name {
            return Some(case_type_key == key);
        }
    }
    for (name, attr) in STUDY_XML_ATTRIBUTE_FLAGS {
        if flag == name {
            return Some(node_has_attribute(attr));
        }
    }
    None
}

/// The root template (`Main.htm`) flag rules (§23.5): `JAVA` is a stored
/// boolean of the report request (interactive script); `LOGO` and
/// `SIMSUMMARY` are set when the corresponding stored value of the
/// report request is non-empty; `REPORT_PROPERTIES` and
/// `PROJECT_PROPERTIES` are set when their property lists are non-empty.
/// Any other name is unsolved (`None`).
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

/// The study template attribute-driven flags (§23.5): the item flags are
/// set when the report's options node for the study has the attribute of
/// the report item the user ticked.
pub const STUDY_ATTRIBUTE_FLAGS: [(&str, &str); 8] = [
    ("SETTINGS", "SimSettings"),
    ("MATERIALS", "SimMaterial"),
    ("SHELLS", "SimShells"),
    ("POINTMASSES", "SimPointMasses"),
    ("POINTMASSPARAMS", "SimPointMassParameters"),
    ("POINTMASSVIEW", "SimPointMassView"),
    ("CONTACTS", "SimContacts"),
    ("CONTACTSVIEW", "SimContactsView"),
];

/// The study-template flags the same function also answers, for which
/// the data each one tests was not written up item by item (§23.5).
pub const STUDY_ALSO_ANSWERED_FLAGS: [&str; 16] = [
    "BONDED",
    "SLIDING",
    "GENERALCONTACT",
    "OFFSETBONDED",
    "FREECONTACT",
    "ROUGH",
    "CONNECTORS",
    "CONNECTORSPARAMS",
    "CONNECTORSVIEW",
    "MESHPARAMS",
    "MESHVIEW",
    "LOCALMESH",
    "LOCALMESHPARAMS",
    "LOCALMESHVIEW",
    "ELEMENTDELETIONS",
    "DAMPING",
];

/// The load-case template attribute-driven flags (§23.5).
pub const LOAD_CASE_ATTRIBUTE_FLAGS: [(&str, &str); 10] = [
    ("LOADS", "SimLoads"),
    ("LOADSPARAMS", "SimLoadsParameters"),
    ("LOADSVIEW", "SimLoadsView"),
    ("CONSTRAINTS", "SimConstraints"),
    ("CONSTRAINTSPARAMS", "SimConstraintsParameters"),
    ("CONSTRAINTSVIEW", "SimConstraintsView"),
    ("RESULTS", "SimResults"),
    ("REACTIONFORCES", "SimResultsReactionForces"),
    ("RESULTSUMMARY", "SimResultsSummary"),
    ("STATICRESULTSUMMARY", "SimResultsSummary"),
];

/// `MODALRESULTSUMMARY` and `BUCKLINGRESULTSUMMARY` also depend on the
/// study's case type (`SimCaseModalFrequencies`,
/// `SimCaseStructuralBuckling`) (§23.5).
pub const CASE_TYPE_DEPENDENT_LOAD_CASE_FLAGS: [(&str, &str); 2] = [
    ("MODALRESULTSUMMARY", "SimCaseModalFrequencies"),
    ("BUCKLINGRESULTSUMMARY", "SimCaseStructuralBuckling"),
];

/// The load-case flags whose exact tests were not written up (§23.5).
pub const LOAD_CASE_ALSO_ANSWERED_FLAGS: [&str; 11] = [
    "PRESERVEDBOUNDARIES",
    "SYMMETRYPLANES",
    "SYMMETRYPLANEPARAMS",
    "SYMMETRYPLANEVIEW",
    "TOCRITERIA",
    "TOGOALS",
    "GUIDEDRESULTS",
    "REACTIONFORCESDATA",
    "CENTEROFMASS",
    "HAS_CONSTRAINTS_DATA",
    "HAS_CONTACTS_DATA",
];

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
        assert_eq!(extract_variables("$$SimReportItem_1$"), ["SimReportItem_1"]);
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
        // Unclosed condition (no closing paren, not traced): the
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
    fn contact_routing_table() {
        for (key, slot) in [
            ("SimBonded", "Bonded"),
            ("SimOffsetBonded", "OffsetBonded"),
            ("SimSliding", "Sliding"),
            ("SimRough", "Rough"),
            ("SimFreeContact", "FreeContact"),
        ] {
            assert_eq!(route_table_slot(key), Some(slot));
        }
        // A Separation contact is reported in the general-contact table.
        assert_eq!(route_table_slot("SimGeneral"), Some("GeneralContact"));
        // The RBE3 table holds contacts the API cannot name.
        assert_eq!(route_table_slot("SimRBE3"), Some("RBE3"));
        // Any other key: unknown, no row.
        assert_eq!(route_table_slot("SimUnknownKey"), None);
    }

    #[test]
    fn contact_row_facts() {
        assert_eq!(CONTACT_ROW_HEALTH_STATUSES, [1, 5]);
        assert_eq!(CONTACT_CELL_WIDTHS, [15, 15, 35, 20]);
        assert_eq!(CONTACT_MANUAL_PREFIX_KEY, "SimContactManualPrefix");
        assert_eq!(PENETRATION_TYPE_KEYS.len(), 2);
        // The localized type name replaces the table's title placeholder;
        // offset-bonded rows also fill the OffsetBondedData block.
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
    fn study_flag_logic() {
        // Case-type flags.
        assert_eq!(
            study_on_solve_condition("LSS", "SimCaseLSS", |_| false),
            Some(true)
        );
        assert_eq!(
            study_on_solve_condition("LSS", "SimCaseThermalSteady", |_| false),
            Some(false)
        );
        assert_eq!(
            study_on_solve_condition("MODAL", "SimCaseModalFrequencies", |_| false),
            Some(true)
        );
        // XML-attribute flags.
        assert_eq!(
            study_on_solve_condition("FATIGUECASES", "", |a| a == "SimFatigueCases"),
            Some(true)
        );
        assert_eq!(
            study_on_solve_condition("CYCLEHISTORY", "", |_| false),
            Some(false)
        );
        // Any other name: unsolved, goes to the generic solve condition.
        assert_eq!(study_on_solve_condition("JAVA", "", |_| true), None);
        assert_eq!(study_on_solve_condition("SETTINGS", "", |_| true), None);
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
    fn attribute_flag_maps() {
        assert_eq!(STUDY_ATTRIBUTE_FLAGS.len(), 8);
        assert!(STUDY_ATTRIBUTE_FLAGS.contains(&("SETTINGS", "SimSettings")));
        assert!(STUDY_ATTRIBUTE_FLAGS.contains(&("CONTACTSVIEW", "SimContactsView")));
        assert_eq!(STUDY_ALSO_ANSWERED_FLAGS.len(), 16);
        assert!(STUDY_ALSO_ANSWERED_FLAGS.contains(&"DAMPING"));
        assert_eq!(LOAD_CASE_ATTRIBUTE_FLAGS.len(), 10);
        // RESULTSUMMARY and STATICRESULTSUMMARY share one attribute.
        assert!(LOAD_CASE_ATTRIBUTE_FLAGS.contains(&("RESULTSUMMARY", "SimResultsSummary")));
        assert!(LOAD_CASE_ATTRIBUTE_FLAGS.contains(&("STATICRESULTSUMMARY", "SimResultsSummary")));
        assert_eq!(CASE_TYPE_DEPENDENT_LOAD_CASE_FLAGS.len(), 2);
        assert_eq!(LOAD_CASE_ALSO_ANSWERED_FLAGS.len(), 11);
        assert!(LOAD_CASE_ALSO_ANSWERED_FLAGS.contains(&"HAS_CONTACTS_DATA"));
    }
}
