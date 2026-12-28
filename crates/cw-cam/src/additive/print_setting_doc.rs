//! The print-setting document: parameter sets, loading from print-setting XML, the
//! technology-specific initialisation, the body-preset (item) API and `toXML`.
//!
//! A print setting holds header fields, an optional embedded process block (`SLM-Parameter`)
//! for the EBPA family, and parameter sets: body presets (`additional_parameters`, the API's
//! items), one platform set (`platform_parameters`, named `General`) and one exporter set
//! (`exporter_parameters`, named `Export`).

use std::collections::BTreeMap;
use std::fmt::Write as _;

use super::fea::format_f;
use super::print_setting::{technology_from_feature_list, unique_strategy_name};
use crate::error::{CamError, CamResult};
use crate::xml::{self, Element};

/// Path every print-setting namespace URI ends with; the full URI is taken from the document
/// being loaded and written back unchanged.
pub const NAMESPACE_PATH: &str = "/xml/2019/printsetting";

/// Whether a namespace URI is a print-setting namespace: an `http` URI whose path is
/// [`NAMESPACE_PATH`].
#[must_use]
pub fn is_print_setting_namespace(uri: &str) -> bool {
    uri.strip_prefix("http://")
        .and_then(|rest| rest.split_once('/'))
        .is_some_and(|(host, path)| !host.is_empty() && format!("/{path}") == NAMESPACE_PATH)
}
/// Id of the body-preset options group.
pub const BODY_OPTIONS_GROUP: &str = "prm_body_options";
/// Id of the body-preset name parameter.
pub const BODY_PRESET_NAME: &str = "prm_body_preset_name";
/// Id of the body-preset description parameter.
pub const BODY_PRESET_DESCRIPTION: &str = "prm_body_preset_description";
/// Id of the mesh options group.
pub const MESH_OPTIONS_GROUP: &str = "prm_mesh_options";
/// Id of the layer-height parameter.
pub const LAYER_HEIGHT: &str = "prm_layer_height";

/// Technologies of the EBPA family (embedded process block, no generated sets).
pub const EBPA_TECHNOLOGIES: [&str; 7] = [
    "SLA_EBPA",
    "SLS_EBPA",
    "BINDERJET_EBPA",
    "SLM",
    "MPBF",
    "MPBF_NP",
    "EBEAM",
];
/// Technologies with the base behaviour.
pub const BASE_TECHNOLOGIES: [&str; 6] = [
    "SLS",
    "FORMLABS_SLS",
    "SLA",
    "FORMLABS_SLA",
    "MJF",
    "BINDERJET",
];

/// The technology object a setting gets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TechnologyKind {
    /// Metal powder bed and other settings with an embedded process block.
    Ebpa,
    /// Fused filament.
    Fff,
    /// Every other supported technology.
    Base,
}

impl TechnologyKind {
    /// The kind of a technology string (compared exactly); `None` for an unsupported one.
    #[must_use]
    pub fn of(technology: &str) -> Option<TechnologyKind> {
        if EBPA_TECHNOLOGIES.contains(&technology) {
            Some(TechnologyKind::Ebpa)
        } else if technology == "FFF" {
            Some(TechnologyKind::Fff)
        } else if BASE_TECHNOLOGIES.contains(&technology) {
            Some(TechnologyKind::Base)
        } else {
            None
        }
    }
}

/// One parameter. `ptype` is the internal type: file types 6 and 7 are swapped on load and
/// on write, other values 1–5 are kept, anything else becomes 0.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct Parameter {
    /// Id (`prm_...`).
    pub id: String,
    /// Original id.
    pub orig_id: String,
    /// Internal type.
    pub ptype: i32,
    /// Selected integer.
    pub int_selected: i64,
    /// Selected real.
    pub real_selected: f64,
    /// Selected option.
    pub option_selected: String,
    /// Option flag.
    pub option_bool: bool,
    /// String value.
    pub string_value: String,
    /// Unit multiplier.
    pub unit_multiplier: f64,
    /// Option choices in file order.
    pub options: Vec<String>,
}

impl Parameter {
    /// A parameter with every value empty and a multiplier of 1.
    #[must_use]
    pub fn new(id: &str, ptype: i32) -> Self {
        Parameter {
            id: id.to_string(),
            orig_id: String::new(),
            ptype,
            int_selected: 0,
            real_selected: 0.0,
            option_selected: String::new(),
            option_bool: false,
            string_value: String::new(),
            unit_multiplier: 1.0,
            options: Vec::new(),
        }
    }
}

/// The internal type of a file type.
#[must_use]
pub fn type_from_file(file: i32) -> i32 {
    match file {
        1..=5 => file,
        6 => 7,
        7 => 6,
        _ => 0,
    }
}

/// The file type of an internal type.
#[must_use]
pub fn type_to_file(internal: i32) -> i32 {
    match internal {
        0..=5 => internal,
        6 => 7,
        7 => 6,
        _ => 0,
    }
}

/// A parameter group.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct ParameterGroup {
    /// Id.
    pub group_id: String,
    /// Original id.
    pub orig_group_id: String,
    /// Mutually exclusive subgroups.
    pub exclusive_subgroups: bool,
    /// Enabled.
    pub enable: bool,
    /// Optional.
    pub optional: bool,
    /// Platform group.
    pub platform: bool,
    /// Parameters in file order.
    pub parameters: Vec<Parameter>,
}

impl ParameterGroup {
    /// An enabled, non-optional, non-platform group without exclusive subgroups.
    #[must_use]
    pub fn new(id: &str) -> Self {
        ParameterGroup {
            group_id: id.to_string(),
            orig_group_id: id.to_string(),
            exclusive_subgroups: false,
            enable: true,
            optional: false,
            platform: false,
            parameters: Vec::new(),
        }
    }
}

/// What a parameter set is.
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum SetKind {
    /// A body preset (`additional_parameters`).
    BodyPreset,
    /// The platform set (`platform_parameters`).
    Platform,
    /// The exporter set (`exporter_parameters`).
    Exporter,
    /// Legacy default parameters (`default_parameters`), turned into body presets on load.
    Default,
}

/// A named parameter set.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct ParameterSet {
    /// Name (`strategy`).
    pub name: String,
    /// Kind.
    pub kind: SetKind,
    /// Groups in order.
    pub groups: Vec<ParameterGroup>,
}

impl ParameterSet {
    /// The first parameter with that id in any group.
    #[must_use]
    pub fn parameter(&self, id: &str) -> Option<&Parameter> {
        self.groups
            .iter()
            .flat_map(|g| g.parameters.iter())
            .find(|p| p.id == id)
    }

    /// The first parameter with that id in any group, for editing.
    pub fn parameter_mut(&mut self, id: &str) -> Option<&mut Parameter> {
        self.groups
            .iter_mut()
            .flat_map(|g| g.parameters.iter_mut())
            .find(|p| p.id == id)
    }
}

/// Source of the built-in FFF parameter template (product data, supplied at run time; for
/// example read from an installed FFF print-setting file).
pub trait FffTemplate {
    /// A body preset of the template.
    fn body_preset(&self) -> ParameterSet;
    /// The platform set of the template.
    fn platform(&self) -> ParameterSet;
}

/// An FFF template taken from a print-setting document: its first body preset and its
/// platform set.
#[derive(Clone, Debug)]
pub struct TemplateFromSetting {
    body: ParameterSet,
    platform: ParameterSet,
}

impl TemplateFromSetting {
    /// The template of a loaded FFF setting; `None` when it lacks a body preset or a
    /// platform set.
    #[must_use]
    pub fn new(setting: &PrintSetting) -> Option<Self> {
        let body = setting
            .sets
            .iter()
            .find(|s| s.kind == SetKind::BodyPreset)?
            .clone();
        let platform = setting
            .sets
            .iter()
            .find(|s| s.kind == SetKind::Platform)?
            .clone();
        Some(TemplateFromSetting { body, platform })
    }
}

impl FffTemplate for TemplateFromSetting {
    fn body_preset(&self) -> ParameterSet {
        self.body.clone()
    }
    fn platform(&self) -> ParameterSet {
        self.platform.clone()
    }
}

/// The embedded process block of an EBPA-family setting (`SLM-Parameter`): child element
/// texts in the written order. Payload and key are kept byte for byte.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq, Eq)]
pub struct ProcessBlock {
    /// `(element name, text)` of the known children, in [`PROCESS_BLOCK_CHILDREN`] order.
    pub fields: Vec<(String, String)>,
}

/// Children of `SLM-Parameter`, in written order.
pub const PROCESS_BLOCK_CHILDREN: [&str; 15] = [
    "scheme",
    "version",
    "type",
    "uuid",
    "spotsize",
    "buildrate",
    "recoatingtime",
    "name",
    "description",
    "material",
    "layerthickness",
    "password",
    "base64ebpa",
    "prm-name",
    "base64prmdata",
];

impl ProcessBlock {
    /// The text of a child, `""` when absent.
    #[must_use]
    pub fn get(&self, name: &str) -> &str {
        self.fields
            .iter()
            .find(|(k, _)| k == name)
            .map_or("", |(_, v)| v.as_str())
    }
}

/// A print setting (`PrintSetting`).
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct PrintSetting {
    /// Namespace URI of the document the setting was loaded from.
    pub namespace: String,
    /// Document id attribute (−1).
    pub id: i32,
    /// Setting uuid (`solution_uuid`; the API `id`).
    pub solution_uuid: String,
    /// Machine id (`workspace_uuid`).
    pub workspace_uuid: String,
    /// Name.
    pub name: String,
    /// Description.
    pub description: String,
    /// Vendor.
    pub vendor: String,
    /// Machine model.
    pub machine_model: String,
    /// Technology.
    pub technology: String,
    /// Name of the default body preset as loaded (`build_strategy_name`).
    pub build_strategy_name: String,
    /// The embedded process block (EBPA family).
    pub process_block: Option<ProcessBlock>,
    /// Parameter sets in list order.
    pub sets: Vec<ParameterSet>,
    /// Name of the default body preset (`""` when none).
    pub default_name: String,
    /// The PRM file of the EBPA process (read by `base64PRMData`).
    #[serde(skip)]
    pub prm_file: Option<std::path::PathBuf>,
}

fn attr_bool(e: &Element, k: &str) -> bool {
    e.get(k) == Some("true")
}

fn attr_f64(e: &Element, k: &str, default: f64) -> f64 {
    e.get(k)
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(default)
}

fn attr_i64(e: &Element, k: &str) -> i64 {
    e.get(k).and_then(|v| v.trim().parse().ok()).unwrap_or(0)
}

fn read_set(e: &Element, kind: SetKind) -> ParameterSet {
    let name = match kind {
        SetKind::Platform => "General".to_string(),
        SetKind::Exporter => "Export".to_string(),
        _ => e.get("strategy").unwrap_or("").to_string(),
    };
    let groups = e
        .find_all("parameter_group")
        .map(|g| ParameterGroup {
            group_id: g.get("group_id").unwrap_or("").to_string(),
            orig_group_id: g.get("orig_group_id").unwrap_or("").to_string(),
            exclusive_subgroups: attr_bool(g, "exclusive_subgroups"),
            enable: attr_bool(g, "group_enable_flag"),
            optional: attr_bool(g, "group_optional_flag"),
            platform: attr_bool(g, "group_platform_flag"),
            parameters: g
                .find_all("parameter")
                .map(|p| Parameter {
                    id: p.get("parameter_id").unwrap_or("").to_string(),
                    orig_id: p.get("parameter_orig_id").unwrap_or("").to_string(),
                    #[allow(clippy::cast_possible_truncation)]
                    ptype: type_from_file(attr_i64(p, "parameter_type") as i32),
                    int_selected: attr_i64(p, "parameter_int_selected"),
                    real_selected: attr_f64(p, "parameter_real_selected", 0.0),
                    option_selected: p.get("parameter_option_selected").unwrap_or("").to_string(),
                    option_bool: attr_bool(p, "parameter_option_bool"),
                    string_value: p.get("parameter_string_value").unwrap_or("").to_string(),
                    unit_multiplier: attr_f64(p, "parameter_unit_multiplier", 1.0),
                    options: p
                        .find_all("options")
                        .filter_map(|o| o.get("parameter_option").map(str::to_string))
                        .collect(),
                })
                .collect(),
        })
        .collect();
    ParameterSet { name, kind, groups }
}

/// Adds a loaded set: empty sets are dropped; a body preset replaces an earlier one with the
/// same name, and a platform, exporter or default set replaces the earlier one of its kind;
/// the new set goes to the end of the list.
fn add_loaded_set(sets: &mut Vec<ParameterSet>, set: ParameterSet) {
    if set.groups.is_empty() {
        return;
    }
    sets.retain(|s| {
        if set.kind == SetKind::BodyPreset {
            !(s.kind == SetKind::BodyPreset && s.name == set.name)
        } else {
            s.kind != set.kind
        }
    });
    sets.push(set);
}

fn body_options_group(name: &str) -> ParameterGroup {
    let mut g = ParameterGroup::new(BODY_OPTIONS_GROUP);
    let mut n = Parameter::new(BODY_PRESET_NAME, type_from_file(5));
    n.string_value = name.to_string();
    g.parameters.push(n);
    g.parameters
        .push(Parameter::new(BODY_PRESET_DESCRIPTION, type_from_file(7)));
    g
}

fn mesh_options_group() -> ParameterGroup {
    let mut g = ParameterGroup::new(MESH_OPTIONS_GROUP);
    let mut refinement = Parameter::new("prm_mesh_refinement_option", 3);
    refinement.options = ["High", "Medium", "Low", "Custom"]
        .map(str::to_string)
        .to_vec();
    refinement.option_selected = "High".into();
    g.parameters.push(refinement);
    for (id, real, multiplier) in [
        ("prm_mesh_tolerance", 0.005, 10.0),
        ("prm_mesh_normal_tolerance", 10.0, 1.0),
        ("prm_mesh_max_edge_length", 50.0, 10.0),
        ("prm_mesh_grid_aspect_ratio", 20.0, 1.0),
    ] {
        let mut p = Parameter::new(id, 1);
        p.real_selected = real;
        p.unit_multiplier = multiplier;
        g.parameters.push(p);
    }
    g
}

/// Copies the values of every parameter of `generated` from the parameter with the same id
/// in `loaded`, if any.
fn copy_values_by_id(generated: &mut ParameterSet, loaded: &ParameterSet) {
    for p in generated
        .groups
        .iter_mut()
        .flat_map(|g| g.parameters.iter_mut())
    {
        if let Some(src) = loaded.parameter(&p.id) {
            p.int_selected = src.int_selected;
            p.real_selected = src.real_selected;
            p.option_selected.clone_from(&src.option_selected);
            p.option_bool = src.option_bool;
            p.string_value.clone_from(&src.string_value);
        }
    }
}

/// Formats a double with 17 significant digits like C `%.17g`.
#[must_use]
pub fn format_g17(value: f64) -> String {
    if value == 0.0 {
        return if value.is_sign_negative() { "-0" } else { "0" }.to_string();
    }
    if !value.is_finite() {
        return format_f(value);
    }
    let sci = format!("{value:.16e}");
    let (mantissa, exp) = sci.split_once('e').expect("scientific form");
    let exp: i32 = exp.parse().expect("exponent");
    if (-4..17).contains(&exp) {
        let decimals = usize::try_from(16 - exp).unwrap_or(0);
        let fixed = format!("{value:.decimals$}");
        if fixed.contains('.') {
            fixed
                .trim_end_matches('0')
                .trim_end_matches('.')
                .to_string()
        } else {
            fixed
        }
    } else {
        let m = if mantissa.contains('.') {
            mantissa.trim_end_matches('0').trim_end_matches('.')
        } else {
            mantissa
        };
        let sign = if exp < 0 { '-' } else { '+' };
        format!("{m}e{sign}{:02}", exp.abs())
    }
}

impl PrintSetting {
    /// Loads a setting from print-setting XML (`createFromXML`).
    ///
    /// # Errors
    /// Code 3 for empty text, malformed XML, a root that is not a `printsetting` element in
    /// the print-setting namespace, or a technology without a technology object.
    pub fn from_xml(text: &str, fff: Option<&dyn FffTemplate>) -> CamResult<PrintSetting> {
        let refuse = || CamError::bad_call("the text is not a print setting this build can load");
        if text.is_empty() {
            return Err(refuse());
        }
        let root = xml::parse(text).map_err(|_| refuse())?;
        if root.name != "printsetting"
            || !root
                .namespace
                .as_deref()
                .is_some_and(is_print_setting_namespace)
        {
            return Err(refuse());
        }
        let mut s = PrintSetting {
            namespace: root.namespace.clone().unwrap_or_default(),
            id: -1,
            solution_uuid: String::new(),
            workspace_uuid: String::new(),
            name: String::new(),
            description: String::new(),
            vendor: String::new(),
            machine_model: String::new(),
            technology: String::new(),
            build_strategy_name: String::new(),
            process_block: None,
            sets: Vec::new(),
            default_name: String::new(),
            prm_file: None,
        };
        let mut feature_list = None;
        for c in &root.children {
            let t = c.text.clone();
            match c.name.as_str() {
                "solution_uuid" => s.solution_uuid = t,
                "workspace_uuid" => s.workspace_uuid = t,
                "name" => s.name = t,
                "description" => s.description = t,
                "vendor" => s.vendor = t,
                "machine_model" => s.machine_model = t,
                "technology" => s.technology = t,
                "solution_feature_list" => feature_list = Some(t),
                "build_strategy_name" => s.build_strategy_name = t,
                _ => {}
            }
        }
        if s.technology.is_empty()
            && let Some(f) = feature_list
        {
            s.technology = technology_from_feature_list(&f).unwrap_or("").to_string();
        }
        let kind = TechnologyKind::of(&s.technology).ok_or_else(refuse)?;
        if kind == TechnologyKind::Ebpa
            && let Some(block) = root.find("SLM-Parameter")
        {
            s.process_block = Some(ProcessBlock {
                fields: PROCESS_BLOCK_CHILDREN
                    .iter()
                    .filter_map(|n| block.find(n).map(|e| ((*n).to_string(), e.text.clone())))
                    .collect(),
            });
        }
        for c in &root.children {
            let kind = match c.name.as_str() {
                "additional_parameters" => SetKind::BodyPreset,
                "platform_parameters" => SetKind::Platform,
                "exporter_parameters" => SetKind::Exporter,
                "default_parameters" => SetKind::Default,
                _ => continue,
            };
            add_loaded_set(&mut s.sets, read_set(c, kind));
        }
        match kind {
            TechnologyKind::Base => s.initialise_base(),
            TechnologyKind::Fff => s.initialise_fff(fff),
            TechnologyKind::Ebpa => {}
        }
        s.default_name = if !s.build_strategy_name.is_empty()
            && s.sets.iter().any(|x| x.name == s.build_strategy_name)
        {
            s.build_strategy_name.clone()
        } else {
            s.sets
                .iter()
                .find(|x| x.kind == SetKind::BodyPreset)
                .map(|x| x.name.clone())
                .unwrap_or_default()
        };
        Ok(s)
    }

    fn has_body_preset(&self) -> bool {
        self.sets.iter().any(|x| x.kind == SetKind::BodyPreset)
    }

    fn has_kind(&self, kind: SetKind) -> bool {
        self.sets.iter().any(|x| x.kind == kind)
    }

    fn initialise_base(&mut self) {
        if !self.has_body_preset() && !self.has_kind(SetKind::Default) {
            self.sets.push(ParameterSet {
                name: "Normal".into(),
                kind: SetKind::BodyPreset,
                groups: vec![body_options_group("Normal"), mesh_options_group()],
            });
        }
        if !self.has_kind(SetKind::Platform) {
            let mut g = ParameterGroup::new("prm_global_options");
            let mut p = Parameter::new(LAYER_HEIGHT, type_from_file(2));
            #[allow(clippy::cast_possible_truncation)]
            {
                p.int_selected = self.layer_thickness().trunc() as i64;
            }
            g.parameters.push(p);
            self.sets.push(ParameterSet {
                name: "General".into(),
                kind: SetKind::Platform,
                groups: vec![g],
            });
        }
        for set in &mut self.sets {
            match set.kind {
                SetKind::BodyPreset | SetKind::Default => {
                    set.kind = SetKind::BodyPreset;
                    let mut generated = ParameterSet {
                        name: set.name.clone(),
                        kind: SetKind::BodyPreset,
                        groups: vec![body_options_group(&set.name), mesh_options_group()],
                    };
                    copy_values_by_id(&mut generated, set);
                    *set = generated;
                }
                SetKind::Platform => {
                    let mut g = ParameterGroup::new("prm_global_options");
                    let mut p = Parameter::new(LAYER_HEIGHT, type_from_file(2));
                    p.int_selected = 100;
                    g.parameters.push(p);
                    let mut generated = ParameterSet {
                        name: set.name.clone(),
                        kind: SetKind::Platform,
                        groups: vec![g],
                    };
                    copy_values_by_id(&mut generated, set);
                    *set = generated;
                }
                SetKind::Exporter => {}
            }
        }
    }

    fn initialise_fff(&mut self, template: Option<&dyn FffTemplate>) {
        let Some(t) = template else {
            for set in &mut self.sets {
                if set.kind == SetKind::Default {
                    set.kind = SetKind::BodyPreset;
                }
            }
            return;
        };
        if !self.has_body_preset() && !self.has_kind(SetKind::Default) {
            let mut b = t.body_preset();
            b.name = "Normal".into();
            b.kind = SetKind::BodyPreset;
            if let Some(p) = b.parameter_mut(BODY_PRESET_NAME) {
                p.string_value = "Normal".into();
            }
            self.sets.push(b);
        }
        if !self.has_kind(SetKind::Platform) {
            let mut p = t.platform();
            p.name = "General".into();
            p.kind = SetKind::Platform;
            self.sets.push(p);
        }
        for set in &mut self.sets {
            let mut generated = match set.kind {
                SetKind::BodyPreset | SetKind::Default => t.body_preset(),
                SetKind::Platform => t.platform(),
                SetKind::Exporter => continue,
            };
            generated.name = set.name.clone();
            generated.kind = if set.kind == SetKind::Platform {
                SetKind::Platform
            } else {
                SetKind::BodyPreset
            };
            copy_values_by_id(&mut generated, set);
            if generated.kind == SetKind::BodyPreset {
                if !generated
                    .groups
                    .iter()
                    .any(|g| g.group_id == BODY_OPTIONS_GROUP)
                {
                    generated.groups.insert(0, body_options_group(&set.name));
                }
                if !generated
                    .groups
                    .iter()
                    .any(|g| g.group_id == MESH_OPTIONS_GROUP)
                {
                    generated.groups.push(mesh_options_group());
                }
            }
            for g in &mut generated.groups {
                if g.group_id == "prm_grp_print_bed_adhesion" {
                    g.optional = true;
                    g.exclusive_subgroups = true;
                }
            }
            *set = generated;
        }
    }

    /// The layer thickness written to `layer_thickness`: for the EBPA family the process
    /// block's `layerthickness` (µm); otherwise the selected value of the first
    /// `prm_layer_height` in any set, not divided by its multiplier; 100 when there is none.
    #[must_use]
    pub fn layer_thickness(&self) -> f64 {
        if let Some(b) = &self.process_block {
            return b.get("layerthickness").trim().parse().unwrap_or(100.0);
        }
        for set in &self.sets {
            if let Some(p) = set.parameter(LAYER_HEIGHT) {
                #[allow(clippy::cast_precision_loss)]
                return if type_to_file(p.ptype) == 2 {
                    p.int_selected as f64
                } else {
                    p.real_selected
                };
            }
        }
        100.0
    }

    /// The technology object of the setting.
    #[must_use]
    pub fn technology_kind(&self) -> Option<TechnologyKind> {
        TechnologyKind::of(&self.technology)
    }

    /// The body presets keyed by name (byte order), the API's item map.
    fn item_map(&self) -> BTreeMap<&str, usize> {
        self.sets
            .iter()
            .enumerate()
            .filter(|(_, s)| s.kind == SetKind::BodyPreset)
            .map(|(i, s)| (s.name.as_str(), i))
            .collect()
    }

    /// Re-keys every body preset whose name parameter no longer matches its name: the
    /// parameter's text is made unique among the other presets and becomes the preset name.
    pub fn reconcile_item_names(&mut self) {
        for i in 0..self.sets.len() {
            if self.sets[i].kind != SetKind::BodyPreset {
                continue;
            }
            let Some(wanted) = self.sets[i]
                .parameter(BODY_PRESET_NAME)
                .map(|p| p.string_value.clone())
            else {
                continue;
            };
            if wanted == self.sets[i].name {
                continue;
            }
            let others: Vec<String> = self
                .sets
                .iter()
                .enumerate()
                .filter(|(j, s)| *j != i && s.kind == SetKind::BodyPreset)
                .map(|(_, s)| s.name.clone())
                .collect();
            let Ok(unique) = unique_strategy_name(&wanted, |n| !others.iter().any(|o| o == n))
            else {
                continue;
            };
            let was_default = self.default_name == self.sets[i].name;
            if let Some(p) = self.sets[i].parameter_mut(BODY_PRESET_NAME) {
                p.string_value.clone_from(&unique);
            }
            self.sets[i].name.clone_from(&unique);
            if was_default {
                self.default_name = unique;
            }
        }
    }

    /// Number of body presets (`count`).
    pub fn count(&mut self) -> usize {
        self.reconcile_item_names();
        self.item_map().len()
    }

    /// The body preset at an index of the name-ordered item map (`item`); `None` (no error)
    /// when out of range.
    pub fn item(&mut self, index: i64) -> Option<&ParameterSet> {
        self.reconcile_item_names();
        let i = usize::try_from(index).ok()?;
        let at = *self.item_map().values().nth(i)?;
        self.sets.get(at)
    }

    /// The body preset with that name (`itemByName`).
    ///
    /// # Errors
    /// Code 3 for an unknown name.
    pub fn item_by_name(&mut self, name: &str) -> CamResult<&mut ParameterSet> {
        self.reconcile_item_names();
        let at = self.index_of(name)?;
        Ok(&mut self.sets[at])
    }

    fn index_of(&self, name: &str) -> CamResult<usize> {
        self.item_map()
            .get(name)
            .copied()
            .ok_or_else(|| CamError::bad_call(format!("there is no body preset '{name}'")))
    }

    /// The default body preset (`getDefaultPrintSettingItem`).
    ///
    /// # Errors
    /// Code 3 when no body preset carries the default name.
    pub fn default_item(&mut self) -> CamResult<&ParameterSet> {
        self.reconcile_item_names();
        let name = self.default_name.clone();
        let at = self
            .index_of(&name)
            .map_err(|_| CamError::bad_call("the setting has no default body preset"))?;
        Ok(&self.sets[at])
    }

    /// Makes a body preset the default (`setDefaultPrintSettingItem`). The current default
    /// name returns at once without a check.
    ///
    /// # Errors
    /// Code 3 for an unknown name.
    pub fn set_default_item(&mut self, name: &str) -> CamResult<()> {
        if name == self.default_name {
            return Ok(());
        }
        self.index_of(name)?;
        self.default_name = name.to_string();
        Ok(())
    }

    /// Deletes a body preset (`deletePrintSettingItem`).
    ///
    /// # Errors
    /// Code 3 for the default preset (checked first) or an unknown name.
    pub fn delete_item(&mut self, name: &str) -> CamResult<()> {
        if name == self.default_name {
            return Err(CamError::bad_call(
                "the default body preset cannot be deleted",
            ));
        }
        let at = self.index_of(name)?;
        self.sets.remove(at);
        Ok(())
    }

    /// Duplicates a body preset (`duplicatePrintSettingItem`): a full copy under a unique
    /// name (written into its name parameter), appended last in the set list.
    ///
    /// # Errors
    /// Code 3 for an unknown name; code 1 when no unique name is left.
    pub fn duplicate_item(&mut self, name: &str) -> CamResult<String> {
        let at = self.index_of(name)?;
        let names: Vec<String> = self.item_map().keys().map(|k| (*k).to_string()).collect();
        let unique = unique_strategy_name(name, |n| !names.iter().any(|o| o == n))?;
        let mut copy = self.sets[at].clone();
        copy.kind = SetKind::BodyPreset;
        copy.name.clone_from(&unique);
        if let Some(p) = copy.parameter_mut(BODY_PRESET_NAME) {
            p.string_value.clone_from(&unique);
        }
        self.sets.push(copy);
        Ok(unique)
    }

    /// The general (0) or exporter (1) set (`parameters`); `None` for other values or when
    /// the setting has no such set.
    #[must_use]
    pub fn parameters(&self, item_type: i32) -> Option<&ParameterSet> {
        let kind = match item_type {
            0 => SetKind::Platform,
            1 => SetKind::Exporter,
            _ => return None,
        };
        self.sets.iter().find(|s| s.kind == kind)
    }

    /// The print-setting XML of the setting (`toXML`).
    #[must_use]
    pub fn to_xml(&self) -> String {
        let mut o = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"no\" ?>\n");
        let _ = writeln!(
            o,
            "<printsetting xmlns=\"{}\" id=\"{}\">",
            xml::escape(&self.namespace),
            self.id
        );
        o.push('\n');
        let header = [
            ("solution_uuid", self.solution_uuid.clone()),
            ("workspace_uuid", self.workspace_uuid.clone()),
            ("name", self.name.clone()),
            ("description", self.description.clone()),
            ("layer_thickness", format_f(self.layer_thickness())),
            ("technology", self.technology.clone()),
            ("vendor", self.vendor.clone()),
            ("machine_model", self.machine_model.clone()),
            ("build_strategy_name", self.default_name.clone()),
        ];
        for (k, v) in header {
            write_leaf(&mut o, 1, k, &v);
            o.push('\n');
        }
        if let Some(b) = &self.process_block {
            o.push_str("  <SLM-Parameter>\n");
            for (k, v) in &b.fields {
                write_leaf(&mut o, 2, k, v);
            }
            o.push_str("  </SLM-Parameter>\n\n");
        }
        let order = [
            (SetKind::BodyPreset, "additional_parameters"),
            (SetKind::Platform, "platform_parameters"),
            (SetKind::Exporter, "exporter_parameters"),
        ];
        for (kind, element) in order {
            for set in self
                .sets
                .iter()
                .filter(|s| s.kind == kind && !s.groups.is_empty())
            {
                write_set(&mut o, element, set);
                o.push('\n');
            }
        }
        o.push_str("</printsetting>\n");
        o
    }
}

fn write_leaf(o: &mut String, depth: usize, name: &str, text: &str) {
    let pad = "  ".repeat(depth);
    if text.is_empty() {
        let _ = writeln!(o, "{pad}<{name}/>");
    } else {
        let _ = writeln!(o, "{pad}<{name}>{}</{name}>", xml::escape(text));
    }
}

fn write_set(o: &mut String, element: &str, set: &ParameterSet) {
    if set.name.is_empty() {
        let _ = writeln!(o, "  <{element}>");
    } else {
        let _ = writeln!(o, "  <{element} strategy=\"{}\">", xml::escape(&set.name));
    }
    for g in &set.groups {
        let _ = writeln!(
            o,
            "    <parameter_group exclusive_subgroups=\"{}\" group_enable_flag=\"{}\" \
             group_id=\"{}\" group_optional_flag=\"{}\" group_platform_flag=\"{}\" \
             orig_group_id=\"{}\">",
            g.exclusive_subgroups,
            g.enable,
            xml::escape(&g.group_id),
            g.optional,
            g.platform,
            xml::escape(&g.orig_group_id)
        );
        for p in &g.parameters {
            let attrs = format!(
                "parameter_id=\"{}\" parameter_int_selected=\"{}\" parameter_option_bool=\"{}\" \
                 parameter_option_selected=\"{}\" parameter_orig_id=\"{}\" \
                 parameter_real_selected=\"{}\" parameter_string_value=\"{}\" \
                 parameter_type=\"{}\" parameter_unit_multiplier=\"{}\"",
                xml::escape(&p.id),
                p.int_selected,
                p.option_bool,
                xml::escape(&p.option_selected),
                xml::escape(&p.orig_id),
                format_g17(p.real_selected),
                xml::escape(&p.string_value),
                type_to_file(p.ptype),
                format_g17(p.unit_multiplier)
            );
            if p.options.is_empty() {
                let _ = writeln!(o, "      <parameter {attrs}/>");
            } else {
                let _ = writeln!(o, "      <parameter {attrs}>");
                for opt in &p.options {
                    let _ = writeln!(
                        o,
                        "        <options parameter_option=\"{}\"/>",
                        xml::escape(opt)
                    );
                }
                o.push_str("      </parameter>\n");
            }
        }
        o.push_str("    </parameter_group>\n");
    }
    let _ = writeln!(o, "  </{element}>");
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::error::ErrorCode;

    /// A print-setting namespace for tests.
    pub(crate) const NAMESPACE: &str = "http://example.com/xml/2019/printsetting";

    #[test]
    fn namespaces_are_recognised_by_their_path() {
        assert!(is_print_setting_namespace(NAMESPACE));
        assert!(!is_print_setting_namespace(
            "http://example.com/xml/2019/other"
        ));
        assert!(!is_print_setting_namespace("http:///xml/2019/printsetting"));
        assert!(!is_print_setting_namespace("urn:x/xml/2019/printsetting"));
        let text = "<printsetting xmlns=\"http://example.com/xml/2018/printsetting\">\
                    <technology>SLS</technology></printsetting>";
        assert!(PrintSetting::from_xml(text, None).is_err());
    }

    fn doc(tech: &str, body: &str) -> String {
        format!(
            "<?xml version=\"1.0\"?><printsetting xmlns=\"{NAMESPACE}\" id=\"7\">\
             <solution_uuid>u-1</solution_uuid><name>N</name><technology>{tech}</technology>\
             <layer_thickness>30.000000</layer_thickness>{body}</printsetting>"
        )
    }

    fn preset(name: &str, extra: &str) -> String {
        format!(
            "<additional_parameters strategy=\"{name}\"><parameter_group group_id=\"g\" \
             orig_group_id=\"g\" exclusive_subgroups=\"false\" group_enable_flag=\"true\" \
             group_optional_flag=\"false\" group_platform_flag=\"false\">\
             <parameter parameter_id=\"prm_body_preset_name\" parameter_type=\"5\" \
             parameter_string_value=\"{name}\"/>{extra}</parameter_group></additional_parameters>"
        )
    }

    #[test]
    fn g17_matches_the_c_format() {
        assert_eq!(format_g17(0.15), "0.14999999999999999");
        assert_eq!(format_g17(10.0), "10");
        assert_eq!(format_g17(0.005), "0.0050000000000000001");
        assert_eq!(format_g17(0.0), "0");
        assert_eq!(format_g17(1e20), "1e+20");
        assert_eq!(format_g17(1.5e-7), "1.4999999999999999e-07");
        assert_eq!(format_g17(-2.5), "-2.5");
    }

    #[test]
    fn parameter_types_six_and_seven_swap_both_ways() {
        for t in 0..=7 {
            assert_eq!(type_to_file(type_from_file(t)), t);
        }
        assert_eq!(type_from_file(6), 7);
        assert_eq!(type_from_file(9), 0);
        assert_eq!(type_from_file(-1), 0);
    }

    #[test]
    fn loading_refuses_unknown_roots_and_technologies() {
        assert_eq!(
            PrintSetting::from_xml("", None).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert!(PrintSetting::from_xml("<x", None).is_err());
        assert!(PrintSetting::from_xml("<printsetting/>", None).is_err());
        for tech in ["", "BJ", "DED", "XYZ"] {
            assert!(
                PrintSetting::from_xml(&doc(tech, ""), None).is_err(),
                "{tech}"
            );
        }
        // Technology from the feature list when the element is absent.
        let text = format!(
            "<printsetting xmlns=\"{NAMESPACE}\"><solution_feature_list>9</solution_feature_list>\
             </printsetting>"
        );
        assert_eq!(
            PrintSetting::from_xml(&text, None).unwrap().technology,
            "SLS"
        );
        // An explicit technology wins whatever the order.
        let text = format!(
            "<printsetting xmlns=\"{NAMESPACE}\"><technology>MJF</technology>\
             <solution_feature_list>9</solution_feature_list></printsetting>"
        );
        assert_eq!(
            PrintSetting::from_xml(&text, None).unwrap().technology,
            "MJF"
        );
    }

    #[test]
    fn header_only_base_settings_get_normal_and_general() {
        let mut s = PrintSetting::from_xml(&doc("SLS", ""), None).unwrap();
        assert_eq!(s.id, -1);
        assert_eq!(s.count(), 1);
        assert_eq!(s.default_name, "Normal");
        let normal = s.default_item().unwrap();
        assert_eq!(normal.groups[0].group_id, BODY_OPTIONS_GROUP);
        assert_eq!(normal.groups[1].group_id, MESH_OPTIONS_GROUP);
        assert_eq!(
            normal.parameter(BODY_PRESET_NAME).unwrap().string_value,
            "Normal"
        );
        assert_eq!(normal.parameter(BODY_PRESET_DESCRIPTION).unwrap().ptype, 6);
        let general = s.parameters(0).unwrap();
        assert_eq!(general.name, "General");
        assert_eq!(general.parameter(LAYER_HEIGHT).unwrap().int_selected, 100);
        assert!(s.parameters(1).is_none());
        assert!(s.parameters(5).is_none());
        // The header layer thickness is not kept.
        assert!(
            s.to_xml()
                .contains("  <layer_thickness>100.000000</layer_thickness>\n")
        );
    }

    #[test]
    fn duplicate_preset_names_keep_the_last_and_move_it_to_the_end() {
        let body = format!(
            "{}{}{}<additional_parameters strategy=\"Empty\"/>",
            preset(
                "A",
                "<parameter parameter_id=\"x\" parameter_int_selected=\"1\"/>"
            ),
            preset("B", ""),
            preset(
                "A",
                "<parameter parameter_id=\"x\" parameter_int_selected=\"2\"/>"
            )
        );
        let s = PrintSetting::from_xml(&doc("SLM", &body), None).unwrap();
        let names: Vec<&str> = s.sets.iter().map(|x| x.name.as_str()).collect();
        assert_eq!(names, vec!["B", "A"]);
        assert_eq!(s.sets[1].parameter("x").unwrap().int_selected, 2);
        // EBPA: nothing generated; the first preset is the default.
        assert_eq!(s.default_name, "B");
    }

    #[test]
    fn items_are_ordered_by_name_and_edited_through_the_api() {
        let body = format!("{}{}{}", preset("b", ""), preset("Z", ""), preset("a", ""));
        let mut s = PrintSetting::from_xml(
            &doc(
                "SLM",
                &format!("<build_strategy_name>a</build_strategy_name>{body}"),
            ),
            None,
        )
        .unwrap();
        assert_eq!(s.default_name, "a");
        let order: Vec<String> = (0..3).map(|i| s.item(i).unwrap().name.clone()).collect();
        assert_eq!(order, vec!["Z", "a", "b"]);
        assert!(s.item(3).is_none());
        assert!(s.item(-1).is_none());
        assert_eq!(s.item_by_name("q").unwrap_err().code, ErrorCode::BadApiCall);
        assert_eq!(s.delete_item("a").unwrap_err().code, ErrorCode::BadApiCall);
        assert_eq!(s.delete_item("q").unwrap_err().code, ErrorCode::BadApiCall);
        assert_eq!(
            s.set_default_item("q").unwrap_err().code,
            ErrorCode::BadApiCall
        );
        // The current default name returns at once.
        s.set_default_item("a").unwrap();
        let copy = s.duplicate_item("b").unwrap();
        assert_eq!(copy, "b 1");
        assert_eq!(s.sets.last().unwrap().name, "b 1");
        assert_eq!(
            s.sets
                .last()
                .unwrap()
                .parameter(BODY_PRESET_NAME)
                .unwrap()
                .string_value,
            "b 1"
        );
        assert_eq!(s.duplicate_item("b").unwrap(), "b 2");
        assert_eq!(
            s.duplicate_item("q").unwrap_err().code,
            ErrorCode::BadApiCall
        );
        s.set_default_item("Z").unwrap();
        s.delete_item("a").unwrap();
        assert_eq!(s.count(), 4);
        // Renaming through the name parameter re-keys lazily and keeps names unique.
        s.item_by_name("Z")
            .unwrap()
            .parameter_mut(BODY_PRESET_NAME)
            .unwrap()
            .string_value = "b".into();
        assert_eq!(s.item(0).unwrap().name, "b");
        assert!(s.sets.iter().any(|x| x.name == "b 3"));
        assert_eq!(s.default_name, "b 3");
        assert!(s.default_item().is_ok());
    }

    #[test]
    fn to_xml_writes_the_layout_in_order() {
        let body = format!(
            "<SLM-Parameter><type>ebpa</type><layerthickness>30</layerthickness>\
             <password>k</password></SLM-Parameter>{}",
            preset(
                "P",
                "<parameter parameter_id=\"r\" parameter_type=\"6\" \
                     parameter_real_selected=\"0.15\" parameter_unit_multiplier=\"10\">\
                     <options parameter_option=\"o1\"/><options/></parameter>"
            )
        );
        let s = PrintSetting::from_xml(&doc("SLM", &body), None).unwrap();
        let x = s.to_xml();
        let expected_head = format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"no\" ?>\n\
             <printsetting xmlns=\"{NAMESPACE}\" id=\"-1\">\n\n  <solution_uuid>u-1</solution_uuid>\n\n\
             \x20 <workspace_uuid/>\n\n  <name>N</name>\n\n  <description/>\n\n\
             \x20 <layer_thickness>30.000000</layer_thickness>\n\n  <technology>SLM</technology>\n\n\
             \x20 <vendor/>\n\n  <machine_model/>\n\n  <build_strategy_name>P</build_strategy_name>\n\n\
             \x20 <SLM-Parameter>\n    <type>ebpa</type>\n    <layerthickness>30</layerthickness>\n\
             \x20   <password>k</password>\n  </SLM-Parameter>\n\n"
        );
        assert!(x.starts_with(&expected_head), "{x}");
        assert!(x.contains(
            "parameter_real_selected=\"0.14999999999999999\" parameter_string_value=\"\" \
             parameter_type=\"6\" parameter_unit_multiplier=\"10\">\n\
             \x20       <options parameter_option=\"o1\"/>\n      </parameter>\n"
        ));
        assert!(x.ends_with("  </additional_parameters>\n\n</printsetting>\n"));
        // A round trip is stable.
        let again = PrintSetting::from_xml(&x, None).unwrap();
        assert_eq!(again.to_xml(), x);
    }

    #[test]
    fn fff_settings_are_rebuilt_from_the_template() {
        let template_doc = format!(
            "{}<platform_parameters strategy=\"x\"><parameter_group group_id=\"pg\">\
             <parameter parameter_id=\"prm_layer_height\" parameter_type=\"1\" \
             parameter_real_selected=\"0.2\"/></parameter_group></platform_parameters>",
            preset(
                "T",
                "<parameter parameter_id=\"speed\" parameter_type=\"1\" \
                 parameter_real_selected=\"5\"/></parameter_group>\
                 <parameter_group group_id=\"prm_grp_print_bed_adhesion\"><parameter \
                 parameter_id=\"a\"/>"
            )
        );
        let template_setting = PrintSetting::from_xml(&doc("FFF", &template_doc), None).unwrap();
        let t = TemplateFromSetting::new(&template_setting).unwrap();
        // A header-only FFF file gets Normal and General from the template.
        let mut s = PrintSetting::from_xml(&doc("FFF", ""), Some(&t)).unwrap();
        assert_eq!(s.count(), 1);
        let normal = s.default_item().unwrap().clone();
        assert_eq!(normal.name, "Normal");
        assert_eq!(normal.groups[0].group_id, BODY_OPTIONS_GROUP);
        assert_eq!(normal.groups.last().unwrap().group_id, MESH_OPTIONS_GROUP);
        let adhesion = normal
            .groups
            .iter()
            .find(|g| g.group_id == "prm_grp_print_bed_adhesion")
            .unwrap();
        assert!(adhesion.optional && adhesion.exclusive_subgroups);
        assert_eq!(s.parameters(0).unwrap().name, "General");
        assert_eq!(s.layer_thickness(), 0.2);
        // A file with its own preset keeps its values, copied by id.
        let own = preset(
            "Mine",
            "<parameter parameter_id=\"speed\" parameter_type=\"1\" parameter_real_selected=\"9\"/>",
        );
        let s = PrintSetting::from_xml(&doc("FFF", &own), Some(&t)).unwrap();
        let mine = s.sets.iter().find(|x| x.name == "Mine").unwrap();
        assert_eq!(mine.parameter("speed").unwrap().real_selected, 9.0);
        assert_eq!(
            s.sets
                .iter()
                .filter(|x| x.kind == SetKind::BodyPreset)
                .count(),
            1
        );
    }
}
