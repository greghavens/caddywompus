//! Transient library built from the project reader's Tools and System_pars data.
//! Geometry is held in centimetres, even for inch-based projects.
use super::{Segment, Tool, ToolLibrary, ToolType, ToolUnit};
use serde_json::{Value as Json, json};
use std::{fmt::Write, path::Path};
use uuid::Uuid;

fn issue(code: u32) -> (&'static str, &'static str) {
    match code {
        0 => (
            "EXTRACTION_FAILED",
            "The project reader could not extract tools.",
        ),
        1 => ("JSON_PARSE_FAILED", "The tool data is not valid JSON."),
        2 => ("EMPTY_PROJECT", "No tools were found."),
        3 => (
            "INVALID_POWERMILL_DATA_FORMAT",
            "The project data is missing a required field or has the wrong shape.",
        ),
        4 => (
            "UNEXPECTED_POWERMILL_DATA",
            "The project contains additional fields.",
        ),
        5 => (
            "MISSING_UNITS",
            "Units were missing. Lengths were interpreted in millimetres.",
        ),
        100 => (
            "UNEXPECTED_TOOL_TYPE",
            "The cutter type was not recognized.",
        ),
        101 => (
            "UNSUPPORTED_TOOL_TYPE",
            "No equivalent cutter is available.",
        ),
        102 => (
            "EXCEPTION_RAISED_DURING_CONVERSION",
            "The tool could not be converted.",
        ),
        103 => (
            "MISSING_TOOL_DIAMETER",
            "A positive cutter diameter is required.",
        ),
        104 => (
            "NO_CUTTING_DATA",
            "No usable cutting data was supplied. The default preset was kept.",
        ),
        105 => (
            "SHAFT_GEOMETRY_FROM_FALLBACK",
            "Shaft dimensions were inferred.",
        ),
        106 => (
            "RECLASSIFY_GRIPPED_CUTTER_AS_SHAFT",
            "The gripped portion was moved to the shaft.",
        ),
        107 => (
            "GRIPPED_FLUTE_CANT_CONVERT_TO_SHANK",
            "The gripped flute could not be represented as a shank.",
        ),
        108 => (
            "CUTTER_LENGTH_FROM_FALLBACK",
            "The cutter length was estimated.",
        ),
        250 => (
            "HOLDER_NOT_PRESCANNED",
            "The holder was absent from the project index.",
        ),
        251 => (
            "MISSING_HOLDER_GEOMETRY",
            "Holder dimensions were unavailable.",
        ),
        252 => (
            "HOLDER_GEOMETRY_FROM_FALLBACK",
            "Holder dimensions were inferred.",
        ),
        253 => ("GAP_BELOW_HOLDER", "A gap separates the holder and shaft."),
        300 => (
            "BAD_TOOL_PROFILE_GEOMETRY",
            "The cutter profile could not be converted.",
        ),
        301 => (
            "MALFORMED_TOOL_PROFILE_SPAN",
            "A profile segment is invalid.",
        ),
        302 => (
            "NON_MONOTONIC_PROFILE",
            "The cutter profile reverses height.",
        ),
        303 => ("NEGATIVE_PROFILE_RADIUS", "A profile radius is negative."),
        304 => ("EMPTY_TOOL_PROFILE", "The cutter profile has no segments."),
        310 => (
            "CUTTER_CLAMPED_TO_SHANK",
            "The cutter was shortened to meet the shank.",
        ),
        320 => (
            "TAPER_TIP_DIMENSION_CLAMPED",
            "The tapered tip was raised to the minimum diameter.",
        ),
        321 => (
            "TAPER_SHOULDER_SHAFT_WIDENED",
            "The shaft was widened at the shoulder.",
        ),
        330 => ("TAP_HAND_ASSUMED", "The tap was treated as right-handed."),
        340 => (
            "SLOT_UPPER_TIP_RADIUS_DIFFERENT",
            "The slot cutter has unequal corner radii.",
        ),
        350 => (
            "DOVETAIL_NON_ZERO_UPPER_TIP_RADIUS",
            "The dovetail has a rounded upper edge.",
        ),
        360 => (
            "BARREL_CONFIGURATION_INVALID",
            "The barrel dimensions are inconsistent.",
        ),
        370 => (
            "BAD_OFF_CENTRE_TIP_RADIUS_GEOMETRY",
            "The off-centre tip cannot be represented.",
        ),
        371 => (
            "OFF_CENTRE_TIP_RADIUS_RECTANGULAR_PROFILE",
            "A flat profile was used for the tip.",
        ),
        _ => ("UNKNOWN", "Unrecognized import issue."),
    }
}
/// Description for a numeric project importer diagnostic.
pub fn issue_description(code: u32) -> &'static str {
    issue(code).1
}
fn severity(code: u32) -> usize {
    match code {
        0 | 1 | 3 => 0,
        5 | 104..=108 | 250..=253 | 302 | 303 | 310 | 320 | 321 | 340 | 350 => 2,
        2 | 4 | 330 | 371 => 3,
        _ => 1,
    }
}
fn diagnostics(codes: &[u32]) -> Vec<Json> {
    codes.iter().map(|&code|{
 let s=severity(code);
 json!({"code":code,"codeName":issue(code).0,"severity":s,"severityName":["LibraryBlocking","ToolBlocking","Warning","Info"][s],"detail":""})
 }).collect()
}
#[derive(Clone, Debug)]
struct Entry {
    name: String,
    kind: &'static str,
    tool: Option<Tool>,
    issues: Vec<u32>,
}
impl Entry {
    fn holder(&self) -> bool {
        self.tool
            .as_ref()
            .is_some_and(|t| t.tool_type == ToolType::Holder)
    }
    fn failed(&self, warnings: bool) -> bool {
        self.tool.is_none()
            || self
                .issues
                .iter()
                .any(|&c| severity(c) <= if warnings { 1 } else { 2 })
    }
}
/// Imported tools, standalone holders and import diagnostics before library conversion.
#[derive(Clone, Debug)]
pub struct ImportedToolLibrary {
    /// Keep usable cutters with warnings. Errors always prevent conversion.
    pub include_tools_with_warnings: bool,
    entries: Vec<Entry>,
    issues: Vec<u32>,
}
impl Default for ImportedToolLibrary {
    fn default() -> Self {
        Self {
            include_tools_with_warnings: true,
            entries: vec![],
            issues: vec![],
        }
    }
}
impl ImportedToolLibrary {
    fn failed(code: u32) -> Self {
        Self {
            issues: vec![code],
            ..Default::default()
        }
    }
    /// Extract from the named project through the local host's project reader.
    pub fn from_project<E>(path: &Path, extract: impl FnOnce(&Path) -> Result<Vec<u8>, E>) -> Self {
        match extract(path) {
            Ok(bytes) => Self::from_extracted_json(&bytes),
            Err(_) => Self::failed(0),
        }
    }
    /// Read a project extraction directly, retaining failed rows for diagnostics.
    pub fn from_extracted_json(bytes: &[u8]) -> Self {
        let Ok(data) = serde_json::from_slice::<Json>(bytes) else {
            return Self::failed(1);
        };
        let Some(fields) = data.as_object() else {
            return Self::failed(3);
        };
        if fields.is_empty() {
            return Self::failed(2);
        }
        let (Some(tools), Some(system)) =
            (data["Tools"].as_array(), data["System_pars"].as_object())
        else {
            return Self::failed(3);
        };
        let mut out = Self::default();
        if fields.len() > 2 {
            out.issues.push(4)
        }
        if tools.is_empty() {
            out.issues.push(2)
        }
        let unit = match system.get("Units").and_then(Json::as_str) {
            Some(u) if u.eq_ignore_ascii_case("imperial") => ToolUnit::Inches,
            Some(_) => ToolUnit::Millimeters,
            None => {
                out.issues.push(5);
                ToolUnit::Millimeters
            }
        };
        for t in tools {
            let entry = convert(t, unit);
            out.entries.push(entry);
        }
        let mut holders: Vec<Tool> = vec![];
        for row in &out.entries {
            let Some(t) = &row.tool else { continue };
            let segments = &t.geometry.holder_sections;
            if segments.is_empty()
                || holders
                    .iter()
                    .any(|h| h.geometry.holder_sections == *segments)
            {
                continue;
            }
            let mut holder = Tool::new(&Uuid::new_v4().to_string(), ToolType::Holder);
            holder.unit = unit;
            holder.description = t.description.clone();
            holder.geometry.holder_sections = segments.clone();
            holders.push(holder);
        }
        out.entries.extend(holders.into_iter().map(|t| Entry {
            name: t.description.clone(),
            kind: "Holder",
            tool: Some(t),
            issues: vec![],
        }));
        out
    }
    /// Number of standalone holder definitions.
    pub fn number_of_holders(&self) -> usize {
        self.entries.iter().filter(|e| e.holder()).count()
    }
    /// Cutter count after applying the current warning policy.
    pub fn number_of_succeeded_tool_imports(&self) -> usize {
        self.entries
            .iter()
            .filter(|e| !e.holder() && !e.failed(self.include_tools_with_warnings))
            .count()
    }
    /// Rejected cutters including excluded warnings.
    pub fn number_of_failed_tool_imports(&self) -> usize {
        self.entries.len() - self.number_of_holders() - self.number_of_succeeded_tool_imports()
    }
    /// Produce an independent library in project order.
    pub fn convert_to_tool_library(&self) -> ToolLibrary {
        let mut lib = ToolLibrary::create_empty();
        for e in &self.entries {
            if !e.failed(self.include_tools_with_warnings)
                && let Some(tool) = &e.tool
            {
                lib.add(tool.clone());
            }
        }
        lib
    }
    /// Diagnostics include rejected cutters, so changing the warning filter is reversible.
    pub fn generate_import_diagnostics_json(&self) -> String {
        let tools:Vec<_>=self.entries.iter().map(|e|json!({"name":e.name,"kind":if e.holder(){"Holder"}else{"Tool"},"pmlToolType":e.kind,"valid":e.tool.is_some(),"failed":e.failed(self.include_tools_with_warnings),"issues":diagnostics(&e.issues)})).collect();
        json!({"includeToolsWithWarnings":self.include_tools_with_warnings,"libraryIssues":diagnostics(&self.issues),"tools":tools}).to_string()
    }
    /// Text summary with issues grouped by cutter.
    pub fn generate_import_report(&self) -> String {
        let mut s = format!(
            "{} cutters imported, {} rejected, {} holders\n",
            self.number_of_succeeded_tool_imports(),
            self.number_of_failed_tool_imports(),
            self.number_of_holders()
        );
        for &c in &self.issues {
            writeln!(s, "[{c}] {}", issue_description(c)).unwrap()
        }
        for e in &self.entries {
            writeln!(s, "{} ({})", e.name, e.kind).unwrap();
            for &c in &e.issues {
                writeln!(s, "  [{c}] {}", issue_description(c)).unwrap()
            }
        }
        s
    }
}
