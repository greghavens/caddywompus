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
 json!({"code":code,"codeName":issue(code).0,"severity":s,"severityName":(["LibraryBlocking","ToolBlocking","Warning","Info"][s]),"detail":""})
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

fn number(v: &Json) -> Option<f64> {
    let v = v.get("Value").unwrap_or(v);
    v.as_f64()
        .or_else(|| v.as_str()?.parse().ok())
        .filter(|n| n.is_finite())
}
fn shape(name: &str) -> (&'static str, Option<ToolType>) {
    use ToolType::*;
    let (label, kind) = match name {
        "end_mill" | "endmill" => ("End mill", FlatEndMill),
        "ball_nosed" | "ballnosed" => ("Ball nosed", BallEndMill),
        "tip_radiused" => ("Tip radiused", BullNoseEndMill),
        "taper_spherical" => ("Tapered spherical", TaperedMill),
        "taper_tipped" | "taper_tip_radiused" => ("Tapered tipped", TaperedMill),
        "drill" => ("Drill", Drill),
        "tap" => ("Tap", TapRightHand),
        "thread_mill" => ("Thread mill", ThreadMill),
        "barrel" => ("Barrel", CircleSegmentBarrel),
        "dovetail" => ("Dovetail", DovetailMill),
        "probe" => ("Probe", Probe),
        "tipped_disc" => ("Tipped disc", SlotMill),
        "form" => return ("Form", None),
        "routing" => return ("Routing", None),
        "off_centre_tip_rad" | "off_centre_tip_radiused" => {
            return ("Off-centre tip radiused", None);
        }
        "boring" => return ("Boring", None),
        "chamfer_mill" => return ("Chamfer mill", None),
        "counterbore" | "counter_bore" => return ("Counter bore", None),
        "countersink" | "counter_sink" => return ("Counter sink", None),
        "reamer" => return ("Reamer", None),
        "turn_grooving" => return ("Turn grooving", None),
        "turn_profiling" => return ("Turn profiling", None),
        _ => return ("Invalid", None),
    };
    (label, Some(kind))
}
fn convert(row: &Json, unit: ToolUnit) -> Entry {
    let p = &row["parameters"];
    let name = row["name"].as_str().unwrap_or_default().to_string();
    let (kind, ty) = shape(
        &row["type"]
            .as_str()
            .unwrap_or_default()
            .to_ascii_lowercase(),
    );
    let mut entry = Entry {
        name,
        kind,
        tool: None,
        issues: vec![],
    };
    let Some(ty) = ty else {
        entry.issues.push(match kind {
            "Invalid" => 100,
            "Form" | "Routing" => 304,
            "Off-centre tip radiused" => 370,
            _ => 101,
        });
        return entry;
    };
    let dimension = |key: &str| unit.to_cm(number(&p[key]).unwrap_or_default());
    let diameter = dimension("Diameter");
    if diameter <= 0. || !diameter.is_finite() {
        entry.issues.push(103);
        return entry;
    }
    let mut t = Tool::new(&Uuid::new_v4().to_string(), ty);
    t.unit = unit;
    t.description = entry.name.clone();
    t.product_id = p["Identifier"].as_str().unwrap_or_default().into();
    t.comment = p["Description"].as_str().unwrap_or_default().into();
    if let Some(n) = number(&row["Number"]).or_else(|| number(&p["ToolNumber"])) {
        t.number = n as i32;
        t.length_offset = t.number;
        t.diameter_offset = t.number;
    }
    let g = &mut t.geometry;
    g.cutter_diameter = diameter;
    g.corner_radius = if ty == ToolType::BallEndMill || kind == "Tapered spherical" {
        diameter * 0.5
    } else {
        dimension("TipRadius")
    };
    if g.corner_radius < 0. || g.corner_radius > diameter * 0.5 {
        entry.issues.push(300);
        return entry;
    }
    g.number_of_flutes = number(&p["NumberOfFlutes"]).unwrap_or(1.).max(1.) as u32;
    g.thread_pitch = dimension("Pitch");
    g.taper_angle = number(
        &p[if ty == ToolType::Drill {
            "DrillAngle"
        } else {
            "TaperAngle"
        }],
    )
    .unwrap_or_default();
    g.upper_radius = dimension("UpperTipRadius");
    if ty == ToolType::TapRightHand {
        entry.issues.push(330)
    }
    if ty == ToolType::DovetailMill && g.upper_radius > 0. {
        entry.issues.push(350)
    }
    if ty == ToolType::SlotMill && g.upper_radius != g.corner_radius {
        entry.issues.push(340)
    }
    g.flute_length = dimension("Length");
    if g.flute_length <= 0. {
        entry.issues.push(108);
        g.flute_length = number(&row["tool_length"])
            .map(|v| unit.to_cm(v))
            .filter(|v| *v > 0.)
            .unwrap_or(2. * diameter);
    }
    g.shoulder_length = g.flute_length;
    g.shoulder_diameter = diameter;
    g.shaft_diameter = diameter;
    if let Some(components) = row["assembly"]["components"].as_array() {
        for item in components {
            let holder = match item["component_type"].as_str() {
                Some("Holder" | "holder") => true,
                Some("Shank" | "shank" | "shaft") => false,
                _ => continue,
            };
            let section = item.get("parameters").unwrap_or(item);
            let len = |key: &str| unit.to_cm(number(&section[key]).unwrap_or_default());
            let seg = Segment {
                height: len("Length"),
                lower_diameter: len("LowerDiameter"),
                upper_diameter: len("UpperDiameter"),
            };
            if [seg.lower_diameter, seg.upper_diameter, seg.height]
                .iter()
                .any(|v| !v.is_finite() || *v <= 0.)
            {
                entry.issues.push(if holder { 251 } else { 105 });
                continue;
            }
            if holder {
                g.holder_sections.push(seg)
            } else {
                g.shaft_diameter = seg.upper_diameter;
                g.shaft_sections.push(seg)
            }
        }
    }
    g.overall_length = g.flute_length + g.shaft_sections.iter().map(|s| s.height).sum::<f64>();
    g.body_length = dimension("Overhang");
    if g.body_length <= 0. {
        g.body_length = g.overall_length
    }
    g.overall_length = g.overall_length.max(g.body_length);
    let teeth = g.number_of_flutes;
    let mut has_preset = false;
    for purpose in [
        "roughing",
        "finishing",
        "general",
        "profiling",
        "plunge_milling",
        "slotting",
        "face_milling",
        "drill",
        "copy_milling",
    ] {
        let Some(data) = row.get(purpose).or_else(|| row["presets"].get(purpose)) else {
            continue;
        };
        let (Some(speed), Some(chip)) =
            (number(&data["CuttingSpeed"]), number(&data["FeedPerTooth"]))
        else {
            continue;
        };
        let mm_min = speed
            * if unit == ToolUnit::Inches {
                304.8
            } else {
                1000.
            };
        let rpm = mm_min / (std::f64::consts::PI * diameter * 10.);
        let feed = rpm * f64::from(teeth) * unit.to_cm(chip) * 10.;
        if !rpm.is_finite() || !feed.is_finite() || rpm <= 0. || feed <= 0. {
            continue;
        }
        let preset = if has_preset {
            t.add_preset()
        } else {
            t.preset_mut(0).expect("default preset")
        };
        preset.name = purpose.into();
        preset.spindle_speed = rpm;
        preset.cutting_feed = feed;
        preset.entry_feed = feed;
        preset.exit_feed = feed;
        preset.plunge_feed = feed / 3.;
        preset.ramp_feed = feed / 3.;
        if let Some(stock) = data["StockMaterial"].as_str() {
            preset.stock_materials = vec![stock.into()]
        }
        has_preset = true;
    }
    if !has_preset {
        entry.issues.push(104)
    }
    entry.tool = Some(t);
    entry
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn warnings_filter_without_losing_rows() {
        let tool = json!({"name":"cutter","type":"end_mill","Number":{"Value":6},"parameters":{"Diameter":10,"NumberOfFlutes":4,"Length":15},"assembly":{"components":[{"component_type":"Holder","LowerDiameter":20,"UpperDiameter":30,"Length":25}]}});
        let mut cut = tool.clone();
        cut["finishing"] = json!({"CuttingSpeed":100,"FeedPerTooth":0.05});
        let source = json!({"Tools":[tool,cut,{"type":"boring"},{"type":"drill","parameters":{}}],"System_pars":{"Units":"metric"}});
        let mut lib = ImportedToolLibrary::from_project(Path::new("part"), |_| {
            Ok::<_, ()>(source.to_string().into_bytes())
        });
        assert_eq!(lib.number_of_holders(), 1);
        assert_eq!(lib.number_of_succeeded_tool_imports(), 2);
        assert_eq!(lib.number_of_failed_tool_imports(), 2);
        assert_eq!(lib.convert_to_tool_library().tools().len(), 3);
        lib.include_tools_with_warnings = false;
        assert_eq!(lib.number_of_succeeded_tool_imports(), 1);
        assert_eq!(lib.number_of_failed_tool_imports(), 3);
        let dest = lib.convert_to_tool_library();
        let restored = ToolLibrary::from_json_text(&dest.to_json_text()).unwrap();
        let [mill, holder] = restored.tools() else {
            panic!()
        };
        assert_eq!(mill.number, 6);
        assert_eq!(mill.geometry.cutter_diameter, 1.);
        assert_eq!(holder.tool_type, ToolType::Holder);
        assert_eq!(holder.geometry.holder_sections[0].height, 2.5);
        let preset = mill.default_preset().unwrap();
        assert!((preset.cutting_feed - 2000. / std::f64::consts::PI).abs() < 1e-8);
        let summary: Json = serde_json::from_str(&lib.generate_import_diagnostics_json()).unwrap();
        assert_eq!(summary["tools"][0]["failed"], true);
        assert_eq!(summary["tools"][0]["issues"][0]["severityName"], "Warning");
        assert_eq!(summary["tools"][3]["issues"][0]["code"], 103);
        assert!(
            lib.generate_import_report()
                .contains(issue_description(101))
        );
    }
    #[test]
    fn project_errors_and_inch_tools() {
        for (s, code) in [("x", 1), ("{}", 2), ("{\"Tools\":[]}", 3)] {
            assert_eq!(
                ImportedToolLibrary::from_extracted_json(s.as_bytes()).issues,
                [code]
            );
        }
        let lib=ImportedToolLibrary::from_extracted_json(br#"{"System_pars":{"Units":"Imperial"},"Tools":[{"type":"ballnosed","parameters":{"Diameter":0.5,"Length":1}}]}"#);
        let dest = lib.convert_to_tool_library();
        let ball = &dest.tools()[0];
        assert_eq!(ball.geometry.corner_radius, 0.635);
        assert_eq!(ball.geometry.flute_length, 2.54);
    }
}
