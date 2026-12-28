//! `.mch` JSON machine definitions: reader with the definition checks, writer, interactions,
//! and the conversion to a post [`MachineConfiguration`].

use std::collections::BTreeMap;

use serde_json::{Map, Value as Json};

use super::axis::{Axis, Preference, ResetMode};
use super::config::MachineConfiguration;
use super::range::{Actuator, Range};

/// Newest `general.minimumRevision` this reader accepts; the writer stores it too.
pub const READER_REVISION: i64 = 45_805;

/// Part types the `.mch` reader accepts.
pub const MCH_PART_TYPES: [PartType; 5] = [
    PartType::Linear,
    PartType::Rotary,
    PartType::Static,
    PartType::Head,
    PartType::Table,
];

/// A machine-file problem (each aborts the load).
#[derive(Clone, Debug, PartialEq)]
pub enum MachineFileError {
    /// The text is not JSON.
    Syntax(String),
    /// `units.length`/`units.angle` other than `mm`/`degrees`.
    Units(String),
    /// `conventions.rotation` other than `right-handed`/`left-handed`.
    Rotation(String),
    /// Unsupported part type.
    PartType(String),
    /// Unsupported part control.
    Control(String),
    /// A string was required at the path.
    ExpectedString(String),
    /// A number was required at the path.
    ExpectedNumber(String),
    /// A point or direction without exactly three numbers.
    ExpectedTriple(String),
    /// A node that must be an array.
    ExpectedArray(String),
    /// Spindle speed/torque limits inconsistent.
    Spindle(String),
    /// Tool station or turret values negative or malformed.
    ToolStation(String),
    /// Attach frame directions zero or not perpendicular.
    AttachFrame(String),
    /// A controller configuration without `parts`.
    Controller(String),
    /// Written by a newer version.
    NewerVersion(f64),
    /// An interaction pair without exactly two solids.
    InteractionPair(usize),
    /// Unknown interaction solid type or setting.
    Interaction(String),
    /// I/O failure.
    Io(String),
}

impl std::fmt::Display for MachineFileError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            MachineFileError::Syntax(m) => write!(f, "the machine file is not valid JSON: {m}"),
            MachineFileError::Units(v) => write!(
                f,
                "unsupported unit '{v}'; use \"units\": {{\"length\": \"mm\", \"angle\": \"degrees\"}}"
            ),
            MachineFileError::Rotation(v) => write!(
                f,
                "unsupported rotation convention '{v}'; use \"right-handed\" or \"left-handed\""
            ),
            MachineFileError::PartType(v) => write!(f, "unsupported part type '{v}'"),
            MachineFileError::Control(v) => write!(f, "unsupported part control '{v}'"),
            MachineFileError::ExpectedString(p) => write!(f, "a string is required at {p}"),
            MachineFileError::ExpectedNumber(p) => write!(f, "a number is required at {p}"),
            MachineFileError::ExpectedTriple(p) => {
                write!(f, "three numbers are required at {p}, e.g. [0, 0, 1]")
            }
            MachineFileError::ExpectedArray(p) => write!(f, "an array is required at {p}"),
            MachineFileError::Spindle(m) => write!(f, "invalid spindle: {m}"),
            MachineFileError::ToolStation(m) => write!(f, "invalid tool station: {m}"),
            MachineFileError::AttachFrame(p) => {
                write!(
                    f,
                    "the attach frame of part '{p}' needs perpendicular non-zero directions"
                )
            }
            MachineFileError::Controller(c) => {
                write!(f, "controller configuration '{c}' has no \"parts\" node")
            }
            MachineFileError::NewerVersion(v) => {
                write!(
                    f,
                    "the machine file needs revision {v}, newer than this reader"
                )
            }
            MachineFileError::InteractionPair(i) => {
                write!(f, "interaction pair {i} must list exactly two solids")
            }
            MachineFileError::Interaction(m) => write!(f, "invalid interaction: {m}"),
            MachineFileError::Io(m) => write!(f, "the machine file could not be accessed: {m}"),
        }
    }
}

impl std::error::Error for MachineFileError {}

type R<T> = Result<T, MachineFileError>;

/// Kinematic part types.
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum PartType {
    /// `static`.
    Static,
    /// `head`.
    Head,
    /// `linear`.
    Linear,
    /// `rotary`.
    Rotary,
    /// `table`.
    Table,
    /// `turret`.
    Turret,
    /// `spindle`.
    Spindle,
    /// `tool_station`.
    ToolStation,
    /// `primary_spindle`.
    PrimarySpindle,
    /// `secondary_spindle`.
    SecondarySpindle,
}

impl PartType {
    const NAMES: [(&'static str, PartType); 10] = [
        ("static", PartType::Static),
        ("head", PartType::Head),
        ("linear", PartType::Linear),
        ("rotary", PartType::Rotary),
        ("table", PartType::Table),
        ("turret", PartType::Turret),
        ("spindle", PartType::Spindle),
        ("tool_station", PartType::ToolStation),
        ("primary_spindle", PartType::PrimarySpindle),
        ("secondary_spindle", PartType::SecondarySpindle),
    ];

    /// From the file keyword.
    #[must_use]
    pub fn parse(s: &str) -> Option<PartType> {
        Self::NAMES.iter().find(|(n, _)| *n == s).map(|(_, t)| *t)
    }

    /// The file keyword.
    #[must_use]
    pub fn name(self) -> &'static str {
        Self::NAMES
            .iter()
            .find(|(_, t)| *t == self)
            .map_or("", |(n, _)| *n)
    }
}

/// Part control kinds accepted by the reader (exact case); a linear or rotary part must name
/// one.
pub const CONTROLS: [&str; 6] = [
    "driven",
    "secondary",
    "ancillary",
    "link",
    "subordinate",
    "manual",
];

/// Coolant names a tool station may list.
pub const COOLANTS: [&str; 8] = [
    "flood",
    "mist",
    "air",
    "through_tool",
    "air_through_tool",
    "suction",
    "flood_mist",
    "flood_through_tool",
];

/// Spindle data of a part.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct SpindleData {
    /// Minimum speed (rpm).
    pub min_speed: f64,
    /// Maximum speed (rpm).
    pub max_speed: f64,
    /// Power.
    pub power: f64,
    /// Peak torque.
    pub peak_torque: f64,
    /// Peak torque speed.
    pub peak_torque_speed: Option<f64>,
}

/// Tool station data of a part.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct ToolStationData {
    /// Coolants.
    pub coolants: Vec<String>,
    /// Maximum tool diameter.
    pub max_tool_diameter: f64,
    /// Maximum tool length.
    pub max_tool_length: f64,
    /// Tool interfaces.
    pub tool_interface: Vec<String>,
}

/// A kinematic part (tree).
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct Part {
    /// Id.
    pub id: String,
    /// Type.
    pub kind: PartType,
    /// Name.
    pub name: String,
    /// Control.
    pub control: Option<String>,
    /// Linear direction.
    pub direction: Option<[f64; 3]>,
    /// Rotary axis point and direction.
    pub axis_of_rotation: Option<([f64; 3], [f64; 3])>,
    /// Offset.
    pub offset: [f64; 3],
    /// Lower limit (mm or degrees).
    pub min: Option<f64>,
    /// Upper limit.
    pub max: Option<f64>,
    /// Home.
    pub home: Option<f64>,
    /// Axis value at which the part is modelled (`value_as_modelled`, 0 when absent); axis
    /// motion is measured from it.
    pub value_as_modelled: f64,
    /// Fixed frame of the part (`attach_frame`: point, z and x directions), carried by head and
    /// table parts.
    pub attach_frame: Option<crate::sim::Frame>,
    /// Spindle.
    pub spindle: Option<SpindleData>,
    /// Tool station.
    pub tool_station: Option<ToolStationData>,
    /// Turret index count.
    pub turret_index_count: Option<i64>,
    /// Children.
    pub children: Vec<Part>,
}

/// Controller settings of one axis part.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct ControllerPart {
    /// Coordinate override.
    pub coordinate: Option<i32>,
    /// Home.
    pub home: Option<f64>,
    /// Maximum normal speed.
    pub max_normal_speed: Option<f64>,
    /// Maximum rapid speed.
    pub max_rapid_speed: Option<f64>,
    /// Preference.
    pub preference: Preference,
    /// Reset.
    pub reset: ResetMode,
    /// TCP.
    pub tcp: Option<bool>,
}

/// One controller configuration.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct ControllerConfig {
    /// Head info part id.
    pub head_info_part_id: Option<String>,
    /// Table part id.
    pub table_part_id: Option<String>,
    /// TCP rapid interpolation mode (`Unsynchronized` 0, `Synchronized` 1, `ToolTip` 2); a
    /// missing value reads as 1.
    pub tcp_rapid_interpolation_mode: Option<i32>,
    /// Controller-level maximum feed (mm/min); machining time uses it as the rapid feed.
    pub max_normal_speed: Option<f64>,
    /// Per-part settings.
    pub parts: BTreeMap<String, ControllerPart>,
}

/// Interaction solid types.
pub const SOLID_TYPES: [&str; 8] = [
    "machine_part",
    "stock",
    "fixture",
    "tool",
    "turret_active_tool",
    "turret_inactive_tool",
    "tool_cutter",
    "tool_noncutter",
];

/// One solid of an interaction pair.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq)]
pub struct InteractSolid {
    /// Part id (may be empty for stock/fixture/tool).
    pub id: String,
    /// Solid type keyword.
    pub kind: String,
}

/// Flags of an interaction pair.
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct InteractSetting {
    /// Check collisions.
    pub check_collisions: bool,
    /// Cut stock.
    pub cut_stock: bool,
}

impl InteractSetting {
    /// Both flags false: the pair is ignored.
    #[must_use]
    pub fn ignore(&self) -> bool {
        !self.check_collisions && !self.cut_stock
    }

    /// Two bracketed labelled fields.
    #[must_use]
    pub fn debug_description(&self) -> String {
        format!(
            "[check collisions: {}] [cut stock: {}]",
            self.check_collisions, self.cut_stock
        )
    }
}

/// An interaction pair.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq)]
pub struct InteractPair {
    /// The two solids.
    pub solids: [InteractSolid; 2],
    /// Setting.
    pub setting: InteractSetting,
}

/// Machining-time information (`machining` block).
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct MachiningTimeInformation {
    /// Feed ratio (default 1).
    pub feedrate_ratio: f64,
    /// Tool change time in s (default 15).
    pub tool_change_time: f64,
}

impl Default for MachiningTimeInformation {
    fn default() -> Self {
        MachiningTimeInformation {
            feedrate_ratio: 1.0,
            tool_change_time: 15.0,
        }
    }
}

/// A machine definition read from a `.mch` file.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct MachineDefinition {
    /// The whole document (unknown keys and network settings are kept for writing back).
    pub raw: Json,
    /// Vendor.
    pub vendor: String,
    /// Model.
    pub model: String,
    /// Description.
    pub description: String,
    /// Capabilities.
    pub capabilities: Vec<String>,
    /// Right-handed rotation convention.
    pub right_handed: bool,
    /// Root kinematic parts.
    pub parts: Vec<Part>,
    /// Controller configurations by name.
    pub controllers: BTreeMap<String, ControllerConfig>,
    /// Interaction pairs.
    pub interactions: Vec<InteractPair>,
    /// Machining-time information.
    pub machining: MachiningTimeInformation,
    /// Has a tool changer.
    pub has_tool_changer: bool,
    /// Supports tool preload.
    pub supports_tool_preload: bool,
    /// Number of tools (`None` for `null`/absent).
    pub number_of_tools: Option<u32>,
    /// Post path.
    pub post_path: Option<String>,
    /// Additive technology.
    pub additive_technology: Option<String>,
    /// Platform origin and size (additive).
    pub platform: Option<([f64; 3], [f64; 3])>,
}

fn first_instance<'a>(root: &'a Json, key: &str) -> Option<&'a Map<String, Json>> {
    let obj = root.get(key)?.as_object()?;
    obj.get("default")
        .or_else(|| obj.values().next())
        .and_then(Json::as_object)
}

fn get_str(m: &Map<String, Json>, key: &str, path: &str) -> R<Option<String>> {
    match m.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(Json::String(s)) => Ok(Some(s.clone())),
        Some(_) => Err(MachineFileError::ExpectedString(format!("{path}.{key}"))),
    }
}

fn get_num(m: &Map<String, Json>, key: &str, path: &str) -> R<Option<f64>> {
    match m.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(v) => v
            .as_f64()
            .map(Some)
            .ok_or_else(|| MachineFileError::ExpectedNumber(format!("{path}.{key}"))),
    }
}

fn get_bool(m: &Map<String, Json>, key: &str) -> bool {
    m.get(key).and_then(Json::as_bool).unwrap_or(false)
}

fn triple(v: &Json, path: &str) -> R<[f64; 3]> {
    let a = v
        .as_array()
        .filter(|a| a.len() == 3)
        .ok_or_else(|| MachineFileError::ExpectedTriple(path.to_string()))?;
    let mut out = [0.0; 3];
    for (o, x) in out.iter_mut().zip(a) {
        *o = x
            .as_f64()
            .ok_or_else(|| MachineFileError::ExpectedTriple(path.to_string()))?;
    }
    Ok(out)
}

fn get_triple(m: &Map<String, Json>, key: &str, path: &str) -> R<Option<[f64; 3]>> {
    match m.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(v) => triple(v, &format!("{path}.{key}")).map(Some),
    }
}

fn string_array(v: &Json, path: &str) -> R<Vec<String>> {
    v.as_array()
        .ok_or_else(|| MachineFileError::ExpectedArray(path.to_string()))?
        .iter()
        .map(|x| {
            x.as_str()
                .map(str::to_string)
                .ok_or_else(|| MachineFileError::ExpectedString(path.to_string()))
        })
        .collect()
}

fn parse_part(v: &Json, path: &str) -> R<Part> {
    let m = v
        .as_object()
        .ok_or_else(|| MachineFileError::ExpectedString(path.to_string()))?;
    let id = get_str(m, "id", path)?.unwrap_or_default();
    let path = format!("{path}[{id}]");
    let type_name = get_str(m, "type", &path)?
        .ok_or_else(|| MachineFileError::ExpectedString(format!("{path}.type")))?;
    let kind = PartType::parse(&type_name)
        .filter(|k| MCH_PART_TYPES.contains(k))
        .ok_or(MachineFileError::PartType(type_name))?;
    let name = get_str(m, "name", &path)?.unwrap_or_default();
    // The control is read for axes only, and an axis must have one.
    let control = if matches!(kind, PartType::Linear | PartType::Rotary) {
        let c = get_str(m, "control", &path)?
            .ok_or_else(|| MachineFileError::ExpectedString(format!("{path}.control")))?;
        if !CONTROLS.contains(&c.as_str()) {
            return Err(MachineFileError::Control(c));
        }
        Some(c)
    } else {
        None
    };
    // A rotary part needs both the point and the direction of its axis, and a linear part its
    // direction: each must be three numbers.
    let need = |m: &Map<String, Json>, key: &str| -> R<[f64; 3]> {
        get_triple(m, key, &path)?
            .ok_or_else(|| MachineFileError::ExpectedTriple(format!("{path}.{key}")))
    };
    let axis_of_rotation = match m.get("axis_of_rotation").and_then(Json::as_object) {
        Some(a) => Some((need(a, "point")?, need(a, "direction")?)),
        None if kind == PartType::Rotary => {
            return Err(MachineFileError::ExpectedTriple(format!(
                "{path}.axis_of_rotation"
            )));
        }
        None => None,
    };
    let direction = if kind == PartType::Linear {
        Some(need(m, "direction")?)
    } else {
        get_triple(m, "direction", &path)?
    };
    let attach_frame = match m.get("attach_frame").and_then(Json::as_object) {
        Some(f) => {
            let point = get_triple(f, "point", &path)?.unwrap_or([0.0; 3]);
            let x = get_triple(f, "x_direction", &path)?.unwrap_or([1.0, 0.0, 0.0]);
            let z = get_triple(f, "z_direction", &path)?.unwrap_or([0.0, 0.0, 1.0]);
            Some(
                crate::sim::Frame::make(point, x, z)
                    .ok_or_else(|| MachineFileError::AttachFrame(id.clone()))?,
            )
        }
        None => None,
    };
    let spindle = match m.get("spindle").and_then(Json::as_object) {
        Some(s) => {
            let d = SpindleData {
                min_speed: get_num(s, "min_speed", &path)?.unwrap_or(0.0),
                max_speed: get_num(s, "max_speed", &path)?.unwrap_or(0.0),
                power: get_num(s, "power", &path)?.unwrap_or(0.0),
                peak_torque: get_num(s, "peak_torque", &path)?.unwrap_or(0.0),
                peak_torque_speed: get_num(s, "peak_torque_speed", &path)?,
            };
            let bad = |msg: String| Err(MachineFileError::Spindle(msg));
            if d.min_speed < 0.0 {
                return bad(format!("minimum speed {} is negative", d.min_speed));
            }
            if d.max_speed < 0.0 {
                return bad(format!("maximum speed {} is negative", d.max_speed));
            }
            if d.min_speed > d.max_speed {
                return bad(format!(
                    "minimum speed {} exceeds maximum speed {}",
                    d.min_speed, d.max_speed
                ));
            }
            if let Some(p) = d.peak_torque_speed
                && (p < d.min_speed || p > d.max_speed)
            {
                return bad(format!(
                    "peak torque speed {p} is outside [{}, {}]",
                    d.min_speed, d.max_speed
                ));
            }
            Some(d)
        }
        None => None,
    };
    let tool_station = match m.get("tool_station").and_then(Json::as_object) {
        Some(t) => {
            let d = ToolStationData {
                coolants: match t.get("coolants") {
                    Some(v) => string_array(v, &format!("{path}.coolants"))?,
                    None => Vec::new(),
                },
                max_tool_diameter: get_num(t, "max_tool_diameter", &path)?.unwrap_or(0.0),
                max_tool_length: get_num(t, "max_tool_length", &path)?.unwrap_or(0.0),
                tool_interface: match t.get("tool_interface") {
                    Some(v) => {
                        string_array(v, &format!("{path}.tool_interface")).map_err(|_| {
                            MachineFileError::ToolStation(
                                "tool_interface must be an array of strings".into(),
                            )
                        })?
                    }
                    None => Vec::new(),
                },
            };
            if d.max_tool_length < 0.0 {
                return Err(MachineFileError::ToolStation(
                    "maximum tool length is negative".into(),
                ));
            }
            if d.max_tool_diameter < 0.0 {
                return Err(MachineFileError::ToolStation(
                    "maximum tool diameter is negative".into(),
                ));
            }
            Some(d)
        }
        None => None,
    };
    let turret_index_count = match m.get("turret").and_then(Json::as_object) {
        Some(t) => {
            let n = get_num(t, "index_count", &path)?.unwrap_or(0.0);
            if n < 0.0 {
                return Err(MachineFileError::ToolStation(
                    "turret index count is negative".into(),
                ));
            }
            Some(n as i64)
        }
        None => None,
    };
    let children = match m.get("parts") {
        None | Some(Json::Null) => Vec::new(),
        Some(Json::Array(a)) => a
            .iter()
            .map(|c| parse_part(c, &path))
            .collect::<R<Vec<_>>>()?,
        Some(_) => return Err(MachineFileError::ExpectedArray(format!("{path}.parts"))),
    };
    Ok(Part {
        id,
        kind,
        name,
        control,
        direction,
        axis_of_rotation,
        offset: get_triple(m, "offset", &path)?.unwrap_or([0.0; 3]),
        min: get_num(m, "min", &path)?,
        max: get_num(m, "max", &path)?,
        home: get_num(m, "home", &path)?,
        value_as_modelled: get_num(m, "value_as_modelled", &path)?.unwrap_or(0.0),
        attach_frame,
        spindle,
        tool_station,
        turret_index_count,
        children,
    })
}

fn parse_controller(name: &str, v: &Json) -> R<ControllerConfig> {
    let m = v
        .as_object()
        .ok_or_else(|| MachineFileError::Controller(name.to_string()))?;
    let parts = m
        .get("parts")
        .and_then(Json::as_object)
        .ok_or_else(|| MachineFileError::Controller(name.to_string()))?;
    let path = format!("controller.{name}");
    let mut out = ControllerConfig {
        head_info_part_id: get_str(m, "head_info_part_id", &path)?,
        table_part_id: get_str(m, "table_part_id", &path)?,
        max_normal_speed: get_num(m, "max_normal_speed", &path)?,
        tcp_rapid_interpolation_mode: match get_str(m, "tcp_rapid_interpolation_mode", &path)?
            .as_deref()
        {
            Some("Unsynchronized") => Some(0),
            Some("Synchronized") => Some(1),
            Some("ToolTip") => Some(2),
            None => Some(1),
            _ => None,
        },
        parts: BTreeMap::new(),
    };
    for (id, p) in parts {
        let pm = p
            .as_object()
            .ok_or_else(|| MachineFileError::Controller(name.to_string()))?;
        let ppath = format!("{path}.parts.{id}");
        let preference = match get_str(pm, "preference", &ppath)?.as_deref() {
            Some("negative") => Preference::Negative,
            Some("positive") => Preference::Positive,
            _ => Preference::None,
        };
        let reset = match get_str(pm, "reset", &ppath)?.as_deref() {
            Some("before every operation") => ResetMode::Operation,
            Some("on rewind") => ResetMode::Rewind,
            Some("before and on rewind") => ResetMode::Both,
            _ => ResetMode::Disabled,
        };
        out.parts.insert(
            id.clone(),
            ControllerPart {
                coordinate: get_num(pm, "coordinate", &ppath)?.map(|c| c as i32),
                home: get_num(pm, "home", &ppath)?,
                max_normal_speed: get_num(pm, "max_normal_speed", &ppath)?,
                max_rapid_speed: get_num(pm, "max_rapid_speed", &ppath)?,
                preference,
                reset,
                tcp: pm.get("tcp").and_then(Json::as_bool),
            },
        );
    }
    Ok(out)
}

fn parse_interactions(root: &Json) -> R<Vec<InteractPair>> {
    let Some(inst) = first_instance(root, "interactions") else {
        return Ok(Vec::new());
    };
    let Some(pairs) = inst.get("pairs") else {
        return Ok(Vec::new());
    };
    let pairs = pairs
        .as_array()
        .ok_or_else(|| MachineFileError::ExpectedArray("interactions.pairs".into()))?;
    let mut out = Vec::new();
    for (i, p) in pairs.iter().enumerate() {
        let solids = p
            .get("solids")
            .and_then(Json::as_array)
            .filter(|s| s.len() == 2)
            .ok_or(MachineFileError::InteractionPair(i))?;
        let solid = |s: &Json| -> R<InteractSolid> {
            let kind = s
                .get("type")
                .and_then(Json::as_str)
                .unwrap_or("machine_part");
            if !SOLID_TYPES.contains(&kind) {
                return Err(MachineFileError::Interaction(format!(
                    "unknown solid type '{kind}'"
                )));
            }
            Ok(InteractSolid {
                id: s.get("id").and_then(Json::as_str).unwrap_or("").to_string(),
                kind: kind.to_string(),
            })
        };
        let mut setting = InteractSetting::default();
        if let Some(list) = p.get("setting").and_then(Json::as_array) {
            for s in list {
                match s.as_str() {
                    Some("check_collisions") => setting.check_collisions = true,
                    Some("cut_stock") => setting.cut_stock = true,
                    other => {
                        return Err(MachineFileError::Interaction(format!(
                            "unknown setting {other:?}"
                        )));
                    }
                }
            }
        }
        out.push(InteractPair {
            solids: [solid(&solids[0])?, solid(&solids[1])?],
            setting,
        });
    }
    Ok(out)
}

impl MachineDefinition {
    /// Machining-time options from this machine over `user`: the `default` controller's
    /// maximum feed as rapid feed, and the `machining` block's feed ratio and tool change
    /// time, each only when greater than 0.
    #[must_use]
    pub fn machining_time_options(
        &self,
        user: crate::toolpath::time::MachiningTimeOptions,
    ) -> crate::toolpath::time::MachiningTimeOptions {
        let mut o = user;
        if let Some(r) = self
            .controllers
            .get("default")
            .and_then(|c| c.max_normal_speed)
            && r > 0.0
        {
            o.rapid_feed = r;
        }
        if self.machining.feedrate_ratio > 0.0 {
            o.feed_ratio = self.machining.feedrate_ratio;
        }
        if self.machining.tool_change_time > 0.0 {
            o.tool_change_time = self.machining.tool_change_time;
        }
        o
    }

    /// True when the machine lists the `additive` capability.
    #[must_use]
    pub fn is_additive_capable(&self) -> bool {
        self.capabilities.iter().any(|c| c == "additive")
    }

    /// Reads and validates a `.mch` document.
    ///
    /// # Errors
    /// The first definition problem found.
    pub fn from_json_text(text: &str) -> R<MachineDefinition> {
        let root: Json =
            serde_json::from_str(text).map_err(|e| MachineFileError::Syntax(e.to_string()))?;
        Self::from_json(root)
    }

    /// Reads and validates a parsed `.mch` document.
    ///
    /// # Errors
    /// The first definition problem found.
    pub fn from_json(root: Json) -> R<MachineDefinition> {
        let empty = Map::new();
        let general = root
            .get("general")
            .and_then(Json::as_object)
            .unwrap_or(&empty);
        if let Some(rev) = get_num(general, "minimumRevision", "general")? {
            // Read as an integer and compared unsigned: a negative revision is refused too.
            let rev = rev.trunc() as i64;
            if !(0..=READER_REVISION).contains(&rev) {
                return Err(MachineFileError::NewerVersion(rev as f64));
            }
        }
        let capabilities = match general.get("capabilities") {
            Some(v) => string_array(v, "general.capabilities")?,
            None => Vec::new(),
        };
        let mut right_handed = true;
        let mut parts = Vec::new();
        if let Some(k) = first_instance(&root, "kinematics") {
            if let Some(u) = k.get("units").and_then(Json::as_object) {
                let length = get_str(u, "length", "kinematics.units")?.unwrap_or("mm".into());
                if length != "mm" {
                    return Err(MachineFileError::Units(length));
                }
                let angle = get_str(u, "angle", "kinematics.units")?.unwrap_or("degrees".into());
                if angle != "degrees" {
                    return Err(MachineFileError::Units(angle));
                }
            }
            if let Some(c) = k.get("conventions").and_then(Json::as_object) {
                match get_str(c, "rotation", "kinematics.conventions")?.as_deref() {
                    None | Some("right-handed") => {}
                    Some("left-handed") => right_handed = false,
                    Some(other) => return Err(MachineFileError::Rotation(other.to_string())),
                }
            }
            if let Some(p) = k.get("parts") {
                let arr = p
                    .as_array()
                    .ok_or_else(|| MachineFileError::ExpectedArray("kinematics.parts".into()))?;
                parts = arr
                    .iter()
                    .map(|x| parse_part(x, "kinematics.parts"))
                    .collect::<R<Vec<_>>>()?;
            }
        }
        let mut controllers = BTreeMap::new();
        if let Some(c) = root.get("controller").and_then(Json::as_object) {
            for (name, cfg) in c {
                controllers.insert(name.clone(), parse_controller(name, cfg)?);
            }
        }
        let machining = match first_instance(&root, "machining") {
            Some(m) => MachiningTimeInformation {
                feedrate_ratio: get_num(m, "feedrate_ratio", "machining")?.unwrap_or(1.0),
                tool_change_time: get_num(m, "tool_change_time", "machining")?.unwrap_or(15.0),
            },
            None => MachiningTimeInformation::default(),
        };
        let tooling = first_instance(&root, "tooling");
        let number_of_tools = match tooling {
            Some(t) => get_num(t, "number_of_tools", "tooling")?.map(|n| n.max(0.0) as u32),
            None => None,
        };
        let post_path = match first_instance(&root, "post") {
            Some(p) => get_str(p, "path", "post")?,
            None => None,
        };
        let additive_technology = match first_instance(&root, "additive") {
            Some(a) => get_str(a, "technology", "additive")?,
            None => None,
        };
        let platform = match first_instance(&root, "platform")
            .and_then(|p| p.get("dimensions"))
            .and_then(Json::as_object)
        {
            Some(d) => Some((
                get_triple(d, "origin", "platform.dimensions")?.unwrap_or([0.0; 3]),
                get_triple(d, "size", "platform.dimensions")?.unwrap_or([0.0; 3]),
            )),
            None => None,
        };
        Ok(MachineDefinition {
            vendor: get_str(general, "vendor", "general")?.unwrap_or_default(),
            model: get_str(general, "model", "general")?.unwrap_or_default(),
            description: get_str(general, "description", "general")?.unwrap_or_default(),
            capabilities,
            right_handed,
            parts,
            controllers,
            interactions: parse_interactions(&root)?,
            machining,
            has_tool_changer: tooling.is_some_and(|t| get_bool(t, "has_tool_changer")),
            supports_tool_preload: tooling.is_some_and(|t| get_bool(t, "supports_tool_preload")),
            number_of_tools,
            post_path,
            additive_technology,
            platform,
            raw: root,
        })
    }

    /// Reads a `.mch` file.
    ///
    /// # Errors
    /// I/O or definition problems.
    pub fn read(path: &std::path::Path) -> R<MachineDefinition> {
        let text =
            std::fs::read_to_string(path).map_err(|e| MachineFileError::Io(e.to_string()))?;
        Self::from_json_text(&text)
    }

    /// Writes the definition back (the stored document with the general fields updated).
    ///
    /// # Errors
    /// Disk-space or permission failures.
    pub fn write(&self, path: &std::path::Path) -> R<()> {
        std::fs::write(path, self.to_json_text()).map_err(|e| MachineFileError::Io(e.to_string()))
    }

    /// The document as pretty JSON.
    #[must_use]
    pub fn to_json_text(&self) -> String {
        let mut root = self.raw.clone();
        if let Some(obj) = root.as_object_mut() {
            let g = obj
                .entry("general")
                .or_insert_with(|| Json::Object(Map::new()));
            if let Some(g) = g.as_object_mut() {
                g.insert("vendor".into(), Json::String(self.vendor.clone()));
                g.insert("model".into(), Json::String(self.model.clone()));
                g.insert("description".into(), Json::String(self.description.clone()));
                g.insert("minimumRevision".into(), Json::from(READER_REVISION));
            }
        }
        serde_json::to_string_pretty(&root).unwrap_or_default()
    }

    /// Every part in depth-first order.
    #[must_use]
    pub fn all_parts(&self) -> Vec<&Part> {
        fn walk<'a>(p: &'a Part, out: &mut Vec<&'a Part>) {
            out.push(p);
            for c in &p.children {
                walk(c, out);
            }
        }
        let mut out = Vec::new();
        for p in &self.parts {
            walk(p, &mut out);
        }
        out
    }

    /// The post configuration built from this definition (`createFromMachineDefinition`).
    /// Linear directions are multiplied by +1 on the head side and −1 on the table side; rotary
    /// directions are negated and their limits converted from degrees to radians; the
    /// coordinate is the dominant direction component.
    #[must_use]
    pub fn to_configuration(&self, controller: Option<&str>) -> MachineConfiguration {
        let mut m = MachineConfiguration::empty();
        m.vendor = self.vendor.clone();
        m.model = self.model.clone();
        m.description = self.description.clone();
        m.tool_changer = self.has_tool_changer;
        m.tool_preload = self.supports_tool_preload;
        m.number_of_tools = self.number_of_tools.unwrap_or(100);
        m.feedrate_ratio = self.machining.feedrate_ratio;
        m.tool_change_time = self.machining.tool_change_time;
        let ctrl = controller
            .and_then(|c| self.controllers.get(c))
            .or_else(|| self.controllers.get("default"))
            .or_else(|| self.controllers.values().next());
        let mut gathered: Vec<(Axis, bool)> = Vec::new();
        fn contains(p: &Part, kinds: &[PartType]) -> bool {
            kinds.contains(&p.kind) || p.children.iter().any(|c| contains(c, kinds))
        }
        fn walk(p: &Part, out: &mut Vec<(Part, bool)>) {
            if matches!(p.kind, PartType::Linear | PartType::Rotary) {
                let table = contains(p, &[PartType::Table, PartType::PrimarySpindle]);
                out.push((p.clone(), table));
            }
            for c in &p.children {
                walk(c, out);
            }
        }
        let mut axes = Vec::new();
        for p in &self.parts {
            walk(p, &mut axes);
        }
        for (p, table) in axes {
            let cp = ctrl.and_then(|c| c.parts.get(&p.id));
            let mut axis = if p.kind == PartType::Linear {
                let dir = p.direction.unwrap_or([1.0, 0.0, 0.0]);
                let f = 2.0 * (1.0 - f64::from(u8::from(table))) - 1.0;
                let range = match (p.min, p.max) {
                    (Some(a), Some(b)) => Some(Range::new(a, b, Actuator::Linear)),
                    _ => None,
                };
                Axis::new(
                    Actuator::Linear,
                    table,
                    [dir[0] * f, dir[1] * f, dir[2] * f],
                    p.offset,
                    dominant(dir),
                    range,
                )
            } else {
                let (point, dir) = p.axis_of_rotation.unwrap_or(([0.0; 3], [0.0, 0.0, 1.0]));
                let range = match (p.min, p.max) {
                    (Some(a), Some(b)) => Some(Range::new(
                        a.to_radians(),
                        b.to_radians(),
                        Actuator::Rotational,
                    )),
                    _ => None,
                };
                Axis::new(
                    Actuator::Rotational,
                    table,
                    [-dir[0], -dir[1], -dir[2]],
                    point,
                    dominant(dir),
                    range,
                )
            };
            axis.name = p.name.clone();
            axis.part_id = p.id.clone();
            axis.home = p.home;
            if let Some(cp) = cp {
                if let Some(c) = cp.coordinate {
                    axis.coordinate = c;
                }
                axis.preference = cp.preference;
                axis.reset = cp.reset;
                if let Some(v) = cp.max_normal_speed {
                    axis.maximum_feed = v;
                }
                if let Some(v) = cp.max_rapid_speed {
                    axis.rapid_feed = v;
                }
                if let Some(t) = cp.tcp {
                    axis.tcp = t;
                }
                if cp.home.is_some() {
                    axis.home = cp.home;
                }
            }
            gathered.push((axis, table));
        }
        // Linear axes first so their coordinate slots fill before rotary ones.
        gathered.sort_by_key(|(a, _)| a.actuator == Actuator::Rotational);
        for (axis, _) in gathered {
            let _ = m.add_axis(axis);
        }
        for p in self.all_parts() {
            if let Some(s) = &p.spindle {
                m.maximum_spindle_speed = m.maximum_spindle_speed.max(s.max_speed);
            }
            if let Some(t) = &p.tool_station {
                for c in &t.coolants {
                    if !m.coolants.contains(c) {
                        m.coolants.push(c.clone());
                    }
                }
            }
        }
        m
    }
}

/// 0, 1 or 2 for a direction whose |x|, |y| or |z| is 1 within 1e-6; −1 otherwise.
fn dominant(d: [f64; 3]) -> i32 {
    for (i, c) in d.iter().enumerate() {
        if (c.abs() - 1.0).abs() <= 1e-6 {
            return i as i32;
        }
    }
    -1
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) const SAMPLE: &str = r#"{
      "general": {"vendor": "Acme", "model": "Five", "description": "trunnion", "capabilities": ["milling"], "minimumRevision": 45805},
      "kinematics": {"default": {
        "units": {"length": "mm", "angle": "degrees"},
        "conventions": {"rotation": "right-handed"},
        "parts": [{"id": "base", "type": "static", "parts": [
          {"id": "x", "type": "linear", "name": "X", "control": "driven", "direction": [1,0,0], "min": -300, "max": 300, "parts": [
            {"id": "y", "type": "linear", "name": "Y", "control": "driven", "direction": [0,1,0], "min": -200, "max": 200, "parts": [
              {"id": "a", "type": "rotary", "name": "A", "control": "driven", "axis_of_rotation": {"point": [0,0,0], "direction": [-1,0,0]}, "min": -120, "max": 120, "parts": [
                {"id": "c", "type": "rotary", "name": "C", "control": "link", "axis_of_rotation": {"point": [0,0,0], "direction": [0,0,-1]}, "parts": [
                  {"id": "table", "type": "table"}]}]}]}]},
          {"id": "z", "type": "linear", "name": "Z", "control": "driven", "direction": [0,0,1], "min": -400, "max": 0, "parts": [
            {"id": "head", "type": "head", "spindle": {"min_speed": 0, "max_speed": 12000, "peak_torque_speed": 3000},
             "tool_station": {"coolants": ["flood", "through_tool"], "max_tool_diameter": 50, "max_tool_length": 200}}]}]}]
      }},
      "controller": {"default": {"tcp_rapid_interpolation_mode": "ToolTip", "parts": {"a": {"preference": "negative", "max_rapid_speed": 50}, "c": {"reset": "on rewind"}}}},
      "interactions": {"default": {"pairs": [
        {"solids": [{"id": "head", "type": "machine_part"}, {"id": "table", "type": "machine_part"}], "setting": ["check_collisions"]},
        {"solids": [{"type": "stock"}, {"id": "head", "type": "machine_part"}], "setting": null}]}},
      "machining": {"default": {"feedrate_ratio": 1, "tool_change_time": 12}},
      "tooling": {"default": {"has_tool_changer": true, "supports_tool_preload": false, "number_of_tools": null}},
      "connection": {"default": {"ethernet": {"ip": "192.0.2.1", "port": 1}}}
    }"#;

    #[test]
    fn reads_the_sample() {
        let d = MachineDefinition::from_json_text(SAMPLE).unwrap();
        assert_eq!(d.vendor, "Acme");
        assert_eq!(d.all_parts().len(), 8);
        assert_eq!(d.machining.tool_change_time, 12.0);
        assert_eq!(d.number_of_tools, None);
        assert_eq!(d.interactions.len(), 2);
        assert!(d.interactions[1].setting.ignore());
        assert_eq!(
            d.interactions[0].setting.debug_description(),
            "[check collisions: true] [cut stock: false]"
        );
        assert_eq!(
            d.controllers["default"].tcp_rapid_interpolation_mode,
            Some(2)
        );
        let again = MachineDefinition::from_json_text(&d.to_json_text()).unwrap();
        assert_eq!(again.raw["connection"]["default"]["ethernet"]["port"], 1);
    }

    #[test]
    fn builds_a_post_configuration() {
        let d = MachineDefinition::from_json_text(SAMPLE).unwrap();
        let m = d.to_configuration(None);
        let x = m.linear[0].as_ref().unwrap();
        // X carries the table: direction multiplied by −1.
        assert_eq!(x.vector, [-1.0, 0.0, 0.0]);
        let z = m.linear[2].as_ref().unwrap();
        assert_eq!(z.vector, [0.0, 0.0, 1.0]);
        let a = m.rotary[0].as_ref().unwrap();
        assert_eq!(a.vector, [1.0, 0.0, 0.0]);
        assert_eq!(a.coordinate, 0);
        assert_eq!(a.preference, Preference::Negative);
        assert_eq!(a.rapid_feed, 50.0);
        assert!((a.range.max - 120f64.to_radians()).abs() < 1e-12);
        let c = m.rotary[1].as_ref().unwrap();
        assert_eq!(c.coordinate, 2);
        assert_eq!(c.reset, ResetMode::Rewind);
        assert!(c.is_cyclic());
        assert_eq!(m.number_of_tools, 100);
        assert_eq!(m.maximum_spindle_speed, 12000.0);
        assert_eq!(
            m.coolants,
            vec!["flood".to_string(), "through_tool".to_string()]
        );
        assert_eq!(m.tool_change_time, 12.0);
    }

    fn with(replace: &str, by: &str) -> R<MachineDefinition> {
        assert!(SAMPLE.contains(replace), "{replace}");
        MachineDefinition::from_json_text(&SAMPLE.replace(replace, by))
    }

    #[test]
    fn validation_failures() {
        assert!(matches!(
            with("\"mm\"", "\"in\""),
            Err(MachineFileError::Units(_))
        ));
        assert!(matches!(
            with("\"degrees\"", "\"rad\""),
            Err(MachineFileError::Units(_))
        ));
        assert!(matches!(
            with("right-handed", "sideways"),
            Err(MachineFileError::Rotation(_))
        ));
        assert!(matches!(
            with("\"type\": \"table\"", "\"type\": \"pallet\""),
            Err(MachineFileError::PartType(_))
        ));
        assert!(matches!(
            with("\"driven\"", "\"automatic\""),
            Err(MachineFileError::Control(_))
        ));
        assert!(matches!(
            with("\"direction\": [0,1,0]", "\"direction\": [0,1]"),
            Err(MachineFileError::ExpectedTriple(_))
        ));
        // The pivot point of a rotary axis and the direction of a linear axis are required.
        assert!(matches!(
            with("\"point\": [0,0,0], \"direction\": [-1", "\"direction\": [-1"),
            Err(MachineFileError::ExpectedTriple(p)) if p.ends_with(".point")
        ));
        assert!(matches!(
            with("\"direction\": [0,1,0], ", ""),
            Err(MachineFileError::ExpectedTriple(p)) if p.ends_with(".direction")
        ));
        assert!(matches!(
            with("\"min\": -300", "\"min\": \"low\""),
            Err(MachineFileError::ExpectedNumber(_))
        ));
        assert!(matches!(
            with("\"name\": \"X\"", "\"name\": 5"),
            Err(MachineFileError::ExpectedString(_))
        ));
        assert!(matches!(
            with(
                "\"peak_torque_speed\": 3000",
                "\"peak_torque_speed\": 30000"
            ),
            Err(MachineFileError::Spindle(_))
        ));
        assert!(matches!(
            with("\"min_speed\": 0", "\"min_speed\": -1"),
            Err(MachineFileError::Spindle(_))
        ));
        assert!(matches!(
            with("\"max_tool_length\": 200", "\"max_tool_length\": -2"),
            Err(MachineFileError::ToolStation(_))
        ));
        assert!(matches!(
            with("\"parts\": {\"a\"", "\"partz\": {\"a\""),
            Err(MachineFileError::Controller(_))
        ));
        assert!(matches!(
            with("45805", "45806"),
            Err(MachineFileError::NewerVersion(_))
        ));
        assert!(matches!(
            with("45805", "-1"),
            Err(MachineFileError::NewerVersion(_))
        ));
        assert!(with("45805", "45805.9").is_ok());
        assert!(matches!(
            with("\"type\": \"table\"", "\"type\": \"turret\""),
            Err(MachineFileError::PartType(_))
        ));
        assert!(matches!(
            with("\"type\": \"table\"", "\"kind\": \"table\""),
            Err(MachineFileError::ExpectedString(_))
        ));
        assert!(matches!(
            with(
                "\"name\": \"Y\", \"control\": \"driven\", ",
                "\"name\": \"Y\", "
            ),
            Err(MachineFileError::ExpectedString(_))
        ));
        assert!(matches!(
            with("\"driven\"", "\"Driven\""),
            Err(MachineFileError::Control(_))
        ));
        let d = with("45805", "45805").unwrap();
        assert!(d.to_json_text().contains("\"minimumRevision\": 45805"));
        assert!(matches!(
            with("{\"type\": \"stock\"}, ", ""),
            Err(MachineFileError::InteractionPair(1))
        ));
        assert!(matches!(
            with(
                "{\"id\": \"table\", \"type\": \"table\"}",
                "{\"id\": \"table\", \"type\": \"table\", \"attach_frame\": {\"x_direction\": [1,0,0], \"z_direction\": [1,0,0]}}"
            ),
            Err(MachineFileError::AttachFrame(_))
        ));
        assert!(matches!(
            MachineDefinition::from_json_text("{"),
            Err(MachineFileError::Syntax(_))
        ));
    }

    #[test]
    fn reads_modelled_values_and_attach_frames() {
        let text = SAMPLE
            .replace(
                "\"id\": \"table\", \"type\": \"table\"",
                "\"id\": \"table\", \"type\": \"table\", \"attach_frame\": {\"point\": [1,2,3], \"x_direction\": [0,2,0], \"z_direction\": [0,0,1]}",
            )
            .replace(
                "\"name\": \"A\", ",
                "\"name\": \"A\", \"value_as_modelled\": 90, ",
            );
        let d = MachineDefinition::from_json_text(&text).unwrap();
        let part = |id: &str| *d.all_parts().iter().find(|p| p.id == id).unwrap();
        assert_eq!(part("a").value_as_modelled, 90.0);
        // A missing key reads as 0.
        assert_eq!(part("x").value_as_modelled, 0.0);
        let f = part("table").attach_frame.unwrap();
        assert_eq!(f.origin, [1.0, 2.0, 3.0]);
        assert_eq!(f.x, [0.0, 1.0, 0.0]);
        assert!(part("head").attach_frame.is_none());
    }
}
