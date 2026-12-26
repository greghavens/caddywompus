//! The ODB++ section of a CAM job: output settings and the layer matrix.
//!
//! A CAM job (`.cam`, JSON) lists output sections; the one whose `output_type`
//! is `odb++` describes an ODB++ output. Its keys:
//!
//! * `odb_format_version`: `<V7.0` or `V8.1+` (compared in upper case); absent
//!   keeps the default (`V8.1+`); any other value is an error listing the two.
//! * Sixteen booleans (`generate_job_file`, `compress_output`, the `export_*`
//!   flags, `prepend_netattributes_with_numbersign`, `use_teamhub_location`): an
//!   absent key reads as `false`, a value that is not a boolean is an error.
//! * `output_name`: the product model name, the name of the output folder (or of
//!   the archive, without extension, when the output is compressed). Empty keeps
//!   the default `odb`. A name that is not a valid entity name is an error.
//! * `filename_prefix`: the sub-folder of the output folder the product goes in.
//! * `outputs`: the layer matrix, one entry per ODB++ layer.
//!
//! Errors are collected as messages; parsing stops at the first one.

use serde_json::{Map, Value};

use super::names::is_valid_entity_name;

/// ODB++ format version of the output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OdbVersion {
    /// `<V7.0`: version 7.0.
    V7,
    /// `V8.1+`: version 8.1.
    V8,
}

impl OdbVersion {
    /// `ODB_VERSION_MAJOR`.
    pub fn major(self) -> &'static str {
        match self {
            Self::V7 => "7",
            Self::V8 => "8",
        }
    }

    /// `ODB_VERSION_MINOR`.
    pub fn minor(self) -> &'static str {
        match self {
            Self::V7 => "0",
            Self::V8 => "1",
        }
    }
}

/// Output units of the product (the job's top-level `units`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OdbUnits {
    /// Millimetres (`metric`).
    Metric,
    /// Inches (`imperial`).
    Imperial,
}

/// The output settings of an ODB++ section.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OdbHeader {
    /// Format version.
    pub version: OdbVersion,
    /// Units.
    pub units: OdbUnits,
    /// Sub-folder of the output folder.
    pub filename_prefix: String,
    /// Product model name (output folder or archive name).
    pub output_name: String,
    /// Write `odb_job.odbjob`.
    pub generate_job_file: bool,
    /// Pack the product into an archive.
    pub compress_output: bool,
    /// The step profile comes from the board shape.
    pub step_profile_from_board_shape: bool,
    /// The step profile carries the board cut-outs.
    pub step_profile_board_cutouts: bool,
    /// `UNITS=` lines are written.
    pub export_unit: bool,
    /// Layer feature files start with the feature count.
    pub layer_features_count: bool,
    /// Features carry unique ids.
    pub unique_id: bool,
    /// Net names are replaced by neutral names.
    pub neutral_net_names: bool,
    /// Net attribute names start with `#`.
    pub prepend_net_attributes_with_number_sign: bool,
    /// `misc/info` names the job (`JOB_NAME`) instead of the product model.
    pub job_name_instead_of_product_model_name: bool,
    /// Write `eda/data`.
    pub eda_data: bool,
    /// Component attributes in the EDA data.
    pub eda_component_attributes: bool,
    /// Net attributes in the EDA data.
    pub eda_net_attributes: bool,
    /// Footprint names in the EDA data.
    pub eda_footprint_names: bool,
    /// Write the CAD netlist.
    pub cad_netlist: bool,
    /// Text features carry text attributes.
    pub text_attributes: bool,
    /// Output goes to the hub location (cloud; never honoured locally).
    pub use_teamhub_location: bool,
}

impl Default for OdbHeader {
    fn default() -> Self {
        Self {
            version: OdbVersion::V8,
            units: OdbUnits::Metric,
            filename_prefix: String::new(),
            output_name: "odb".into(),
            generate_job_file: false,
            compress_output: false,
            step_profile_from_board_shape: false,
            step_profile_board_cutouts: false,
            export_unit: false,
            layer_features_count: false,
            unique_id: false,
            neutral_net_names: false,
            prepend_net_attributes_with_number_sign: false,
            job_name_instead_of_product_model_name: false,
            eda_data: false,
            eda_component_attributes: false,
            eda_net_attributes: false,
            eda_footprint_names: false,
            cad_netlist: false,
            text_attributes: false,
            use_teamhub_location: false,
        }
    }
}

/// The section the engine uses when the job has no ODB++ section.
fn default_section() -> Value {
    let mut section = serde_json::json!({"output_type":"odb++"});
    for key in BOOL_KEYS {
        section[key] = Value::Bool(!matches!(
            key,
            "prepend_netattributes_with_numbersign" | "export_text_attributes"
        ));
    }
    section
}

/// The layer type of a matrix row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OdbLayerType {
    /// Component placement layer (`comp_+_top`, `comp_+_bot`).
    Component,
    /// Copper.
    Signal,
    /// Insulation between two copper layers.
    Dielectric,
    /// Legend.
    SilkScreen,
    /// Solder mask.
    SolderMask,
    /// Solder paste.
    SolderPaste,
    /// Drill.
    Drill,
    /// Routing (slots, milling).
    Rout,
    /// Documentation.
    Document,
}

impl OdbLayerType {
    /// The keyword in the job file and the matrix.
    pub fn keyword(self) -> &'static str {
        match self {
            Self::Component => "COMPONENT",
            Self::Signal => "SIGNAL",
            Self::Dielectric => "DIELECTRIC",
            Self::SilkScreen => "SILK_SCREEN",
            Self::SolderMask => "SOLDER_MASK",
            Self::SolderPaste => "SOLDER_PASTE",
            Self::Drill => "DRILL",
            Self::Rout => "ROUT",
            Self::Document => "DOCUMENT",
        }
    }

    /// Parses a keyword (exact spelling).
    pub fn from_keyword(s: &str) -> Option<Self> {
        Some(match s {
            "COMPONENT" => Self::Component,
            "SIGNAL" => Self::Signal,
            "DIELECTRIC" => Self::Dielectric,
            "SILK_SCREEN" => Self::SilkScreen,
            "SOLDER_MASK" => Self::SolderMask,
            "SOLDER_PASTE" => Self::SolderPaste,
            "DRILL" => Self::Drill,
            "ROUT" => Self::Rout,
            "DOCUMENT" => Self::Document,
            _ => return None,
        })
    }
}

/// The layer context of a matrix row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OdbLayerContext {
    /// Part of the fabricated board.
    Board,
    /// Miscellaneous (documentation).
    Misc,
}

impl OdbLayerContext {
    /// The keyword.
    pub fn keyword(self) -> &'static str {
        match self {
            Self::Board => "BOARD",
            Self::Misc => "MISC",
        }
    }
}

/// The side of a matrix row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OdbLayerSide {
    /// No side.
    None,
    /// Top.
    Top,
    /// Inner.
    Inner,
    /// Bottom.
    Bottom,
}

/// Dielectric kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OdbDielectric {
    /// Core.
    Core,
    /// Prepreg.
    Prepreg,
}

impl OdbDielectric {
    /// The keyword in the matrix (`CORE`, `PREPREG`).
    pub fn keyword(self) -> &'static str {
        match self {
            Self::Core => "CORE",
            Self::Prepreg => "PREPREG",
        }
    }
}

/// Which holes a drill or rout layer carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct DrillKinds {
    /// Plated through holes (pads).
    pub pth: bool,
    /// Non-plated holes.
    pub npth: bool,
    /// Vias.
    pub via: bool,
    /// Plated slots.
    pub pslot: bool,
}

/// One row of the layer matrix.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OdbLayerConfig {
    /// Row number (> 0).
    pub row: i32,
    /// Layer name.
    pub name: String,
    /// Context.
    pub context: OdbLayerContext,
    /// Type.
    pub layer_type: OdbLayerType,
    /// Side.
    pub side: OdbLayerSide,
    /// Positive polarity (the only one accepted).
    pub positive: bool,
    /// Board layer numbers drawn into this layer.
    pub layers: Vec<i32>,
    /// Dielectric kind of a dielectric layer.
    pub dielectric: Option<OdbDielectric>,
    /// First layer of a drill or rout span.
    pub start_name: String,
    /// Last layer of a drill or rout span.
    pub end_name: String,
    /// Hole kinds of a drill or rout layer.
    pub drills: DrillKinds,
}

/// A parsed ODB++ section.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OdbJob {
    /// Output settings.
    pub header: OdbHeader,
    /// Layer matrix in job order.
    pub layers: Vec<OdbLayerConfig>,
}

const BOOL_KEYS: [&str; 16] = [
    "generate_job_file",
    "compress_output",
    "export_step_profile_from_board_shape",
    "export_step_profile_board_cutouts",
    "export_unit",
    "export_layer_features_count",
    "export_unique_id",
    "export_neutral_net_names",
    "prepend_netattributes_with_numbersign",
    "export_job_name_instead_of_product_model_name",
    "export_eda_data",
    "export_eda_component_attributes",
    "export_eda_net_attributes",
    "export_eda_footprint_names",
    "export_cad_netlist",
    "export_text_attributes",
];

fn read_bool(o: &Map<String, Value>, key: &str) -> Result<bool, String> {
    match o.get(key) {
        None => Ok(false),
        Some(Value::Bool(b)) => Ok(*b),
        Some(_) => Err(format!("expected boolean for {key}")),
    }
}

fn string_of(v: Option<&Value>) -> String {
    match v {
        Some(Value::String(s)) => s.clone(),
        _ => String::new(),
    }
}

/// Parses the header of an ODB++ section. `units` is the job's top-level unit.
pub fn parse_header(o: &Map<String, Value>, units: OdbUnits) -> Result<OdbHeader, String> {
    let output_type = string_of(o.get("output_type"));
    if output_type != "odb++" {
        return Err("the attribute 'output_type' has an invalid value".into());
    }
    let mut h = OdbHeader {
        units,
        ..OdbHeader::default()
    };
    // Format version.
    match o.get("odb_format_version") {
        None => {}
        Some(v) => {
            let s = match v {
                Value::String(s) => s.to_uppercase(),
                _ => String::new(),
            };
            h.version = match s.as_str() {
                "<V7.0" => OdbVersion::V7,
                "V8.1+" => OdbVersion::V8,
                _ => {
                    return Err("unsupported ODB version".into());
                }
            };
        }
    }
    let mut flags = [false; 16];
    // The job-file flag is read first, then the name, then the others.
    flags[0] = read_bool(o, BOOL_KEYS[0])?;
    let name = string_of(o.get("output_name"));
    if !name.is_empty() {
        if !is_valid_entity_name(&name.to_lowercase()) {
            return Err(format!("invalid ODB++ 'product model' name '{name}'"));
        }
        h.output_name = name;
    }
    for i in 1..16 {
        flags[i] = read_bool(o, BOOL_KEYS[i])?;
    }
    h.use_teamhub_location = read_bool(o, "use_teamhub_location")?;
    h.generate_job_file = flags[0];
    h.compress_output = flags[1];
    h.step_profile_from_board_shape = flags[2];
    h.step_profile_board_cutouts = flags[3];
    h.export_unit = flags[4];
    h.layer_features_count = flags[5];
    h.unique_id = flags[6];
    h.neutral_net_names = flags[7];
    h.prepend_net_attributes_with_number_sign = flags[8];
    h.job_name_instead_of_product_model_name = flags[9];
    h.eda_data = flags[10];
    h.eda_component_attributes = flags[11];
    h.eda_net_attributes = flags[12];
    h.eda_footprint_names = flags[13];
    h.cad_netlist = flags[14];
    h.text_attributes = flags[15];
    h.filename_prefix = string_of(o.get("filename_prefix"));
    Ok(h)
}

fn layer_err_string(key: &str) -> String {
    format!("invalid {key}")
}

/// Parses one matrix row.
pub fn parse_layer(o: &Map<String, Value>) -> Result<OdbLayerConfig, String> {
    let row = match o.get("rowid") {
        Some(Value::Number(n)) => match n.as_i64() {
            Some(v) if v > 0 && v <= i64::from(i32::MAX) => v as i32,
            Some(_) => return Err("invalid rowid".into()),
            None => return Err("invalid rowid".into()),
        },
        _ => return Err("invalid rowid".into()),
    };
    let ty = match o.get("layer_type") {
        Some(Value::String(s)) => OdbLayerType::from_keyword(s)
            .ok_or_else(|| format!("unsupported matrix setting {s}"))?,
        _ => return Err(layer_err_string("layer_type")),
    };
    let context = match o.get("layer_context") {
        Some(Value::String(s)) => match s.as_str() {
            "BOARD" => OdbLayerContext::Board,
            "MISC" => OdbLayerContext::Misc,
            _ => return Err(format!("unsupported matrix setting {s}")),
        },
        _ => return Err(layer_err_string("layer_context")),
    };
    let name = match o.get("name") {
        Some(Value::String(s)) => s.clone(),
        _ => return Err("invalid name".into()),
    };
    if !is_valid_entity_name(&name) {
        return Err(format!("Invalid ODB++ 'name' value '{name}'"));
    }
    let side = match o.get("layer_side") {
        None => OdbLayerSide::None,
        Some(Value::String(s)) => match s.as_str() {
            "top" => OdbLayerSide::Top,
            "inner" => OdbLayerSide::Inner,
            "bottom" => OdbLayerSide::Bottom,
            "" | "none" => OdbLayerSide::None,
            _ => return Err(format!("Invalid ODB++ 'layer_side' value '{s}'")),
        },
        Some(_) => return Err("invalid layer_side".into()),
    };
    let positive = match o.get("polarity") {
        Some(Value::String(s)) if s == "POSITIVE" => true,
        _ => return Err("Invalid Polarity".into()),
    };
    let mut layers = Vec::new();
    match o.get("layers") {
        Some(Value::Array(a)) => {
            for v in a {
                match v.as_i64() {
                    Some(n) if (1..=i64::from(i16::MAX)).contains(&n) => layers.push(n as i32),
                    _ => return Err(format!("Invalid layer value {v}")),
                }
            }
        }
        _ => return Err("invalid layer list".into()),
    }
    let dielectric = if ty == OdbLayerType::Dielectric {
        match o.get("dielectric_type") {
            Some(Value::String(s)) => Some(match s.as_str() {
                "core" => OdbDielectric::Core,
                "prepreg" => OdbDielectric::Prepreg,
                _ => return Err(format!("unsupported matrix setting {s}")),
            }),
            _ => return Err(layer_err_string("dielectric_type")),
        }
    } else {
        None
    };
    let (mut start_name, mut end_name) = (String::new(), String::new());
    let mut drills = DrillKinds::default();
    if matches!(ty, OdbLayerType::Drill | OdbLayerType::Rout) {
        start_name = match o.get("start_name") {
            Some(Value::String(s)) => s.clone(),
            _ => return Err("invalid start_name".into()),
        };
        end_name = match o.get("end_name") {
            Some(Value::String(s)) => s.clone(),
            _ => return Err("invalid end_name".into()),
        };
        let d = match o.get("drills") {
            Some(Value::Object(d)) => d.clone(),
            _ => Map::new(),
        };
        let flag = |k: &str| -> Result<bool, String> {
            match d.get(k) {
                None => Ok(false),
                Some(Value::Bool(b)) => Ok(*b),
                Some(_) => Err(format!("invalid {k}")),
            }
        };
        drills.pth = flag("PTH")?;
        drills.npth = flag("NPTH")?;
        drills.via = flag("VIA")?;
        drills.pslot = flag("PSLOT")?;
        if ty == OdbLayerType::Drill && !(drills.pth || drills.npth || drills.via) {
            return Err("invalid drill selection".into());
        }
    }
    Ok(OdbLayerConfig {
        row,
        name,
        context,
        layer_type: ty,
        side,
        positive,
        layers,
        dielectric,
        start_name,
        end_name,
        drills,
    })
}

/// Finds and parses the ODB++ section of a CAM job's JSON text; the built-in
/// section when the job has none.
pub fn parse_job(text: &str) -> Result<OdbJob, String> {
    let v: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
    if !v.is_object() || v.get("outputs").is_some_and(|x| !x.is_array()) {
        return Err("invalid CAM job".into());
    }
    let units = match v.get("units").and_then(Value::as_str) {
        Some("imperial") => OdbUnits::Imperial,
        _ => OdbUnits::Metric,
    };
    let section = v
        .get("outputs")
        .and_then(Value::as_array)
        .and_then(|a| {
            a.iter()
                .find(|o| o.get("output_type").and_then(Value::as_str) == Some("odb++"))
        })
        .cloned();
    let section = match section {
        Some(s) => s,
        None => default_section(),
    };
    let o = section
        .as_object()
        .ok_or("the ODB++ section is not an object")?;
    let header = parse_header(o, units)?;
    let mut layers = Vec::new();
    let mut rows = std::collections::BTreeSet::new();
    let mut names = std::collections::BTreeSet::new();
    if let Some(outputs) = o.get("outputs") {
        let a = outputs.as_array().ok_or("invalid matrix")?;
        for l in a {
            let lo = l.as_object().ok_or("invalid layer list")?;
            let layer = parse_layer(lo)?;
            if !rows.insert(layer.row) || !names.insert(layer.name.clone()) {
                return Err("duplicate layer row or name".into());
            }
            if ![&layer.start_name, &layer.end_name]
                .iter()
                .all(|n| n.is_empty() || is_valid_entity_name(n))
            {
                return Err("invalid drill span".into());
            }
            layers.push(layer);
        }
    }
    Ok(OdbJob { header, layers })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    #[test]
    fn implicit_and_explicit_sections() {
        let j = parse_job(r#"{"units":"imperial"}"#).unwrap();
        assert!(j.header.compress_output && j.header.eda_data);
        assert_eq!(j.header.units, OdbUnits::Imperial);
        let row = json!({"rowid":1,"layer_type":"SIGNAL","name":"top","layer_context":"BOARD","layers":[1],"polarity":"POSITIVE"});
        let mut job = json!({"outputs":[{"output_type":"odb++","outputs":[row]}]});
        let j = parse_job(&job.to_string()).unwrap();
        assert!(!j.header.compress_output);
        assert_eq!(j.layers[0].layers, [1]);
        job["outputs"][0]["outputs"] = json!([row, row]);
        assert!(parse_job(&job.to_string()).is_err());
        job["outputs"][0]["outputs"] = json!([]);
        job["outputs"][0]["output_name"] = json!("../unsafe");
        assert!(parse_job(&job.to_string()).is_err());
    }
}
