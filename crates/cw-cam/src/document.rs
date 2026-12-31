//! The CAM product of a document: setups, setup groups, folders, patterns, operations, NC
//! programs and additive containers in one object tree, with document-unique stable ids, the
//! tree edits (move, copy, delete), toolpath generation and validity, machining time, the
//! document tool library and setup events.
//!
//! The tree is an arena keyed by operation id. The design is reached only through the
//! [`DesignModel`] seam: model revisions drive validity, bounding boxes give the stock, and
//! curve selections resolve to contours when a toolpath is generated.

mod archive;
mod product;
pub use product::Manufacturing;
use std::collections::BTreeMap;

use cw_math::{BoundingBox3, Point3};

use crate::additive::slice::{Build, BuildSettings};
use crate::additive::{
    Platform,
    orientation::{self, OptimizedOrientationResults, OrientationSettings},
};
use crate::additive::{
    support::{BarSupportSettings, Mesh},
    support_mesh::{self, Kind as SupportKind},
};
use crate::enums::{
    AutomaticGenerationModes, CAMAdditiveContainerTypes, NoteIconColors, OperationStates,
    OperationTypes, SetupStockModes,
};
use crate::error::{CamError, CamResult};
use crate::machine::MachineDefinition;
use crate::machine::builder::{BuilderError, MachineAsset};
use crate::model::{DesignModel, EntityRef};
use crate::params::FloatParameterValueTypes as Fv;
use crate::params::{
    CamParameters, EditContext, GeometryValue, ParameterDef, ParameterKind, UserDefaults,
};
use crate::strategy::{Family, Strategy};
use crate::tool::{Tool, ToolLibrary};
use crate::toolpath::Toolpath;
use crate::toolpath::generate::{GenerationInput, generate};
use crate::toolpath::time::{MachiningTime, MachiningTimeOptions, TimedOperation, calculate};

/// Document-unique, stable object id (`operationId`).
pub type ObjectId = i32;

/// Index of a machine in the document's machine store.
pub type MachineId = usize;

/// Kind of a tree object.
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum ObjectKind {
    /// A setup of a kind.
    Setup(OperationTypes),
    /// A group of setups machined together.
    SetupGroup(OperationTypes),
    /// A folder.
    Folder,
    /// A pattern (its children are repeated per instance).
    Pattern,
    /// An operation.
    Operation,
    /// An NC program.
    NcProgram,
    /// An additive container.
    AdditiveContainer(CAMAdditiveContainerTypes),
}

impl ObjectKind {
    /// Containers that hold operations (setups, groups, folders, patterns, additive
    /// containers).
    #[must_use]
    pub fn is_container(self) -> bool {
        !matches!(self, ObjectKind::Operation | ObjectKind::NcProgram)
    }
}

/// Setup notifications (`CAM.setup*` events).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SetupEventKind {
    /// A setup was created.
    Created,
    /// A setup is about to be deleted.
    Destroying,
    /// A setup is about to become active.
    Activating,
    /// A setup became active.
    Activated,
    /// A setup is about to stop being active.
    Deactivating,
    /// A setup stopped being active.
    Deactivated,
    /// A setup changed.
    Changed,
}

/// One setup event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SetupEvent {
    /// What happened.
    pub kind: SetupEventKind,
    /// The setup.
    pub setup: ObjectId,
}

/// One object of the tree.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct CamObject {
    /// Stable id.
    pub id: ObjectId,
    /// Kind.
    pub kind: ObjectKind,
    /// Browser name.
    pub name: String,
    /// Strategy name (`setup`, `folder`, `pattern` for containers).
    pub strategy: String,
    parent: Option<ObjectId>,
    children: Vec<ObjectId>,
    /// Protected flag (own).
    pub is_protected: bool,
    /// Optional flag (exported to the post).
    pub is_optional: bool,
    /// Suppressed flag (own).
    pub is_suppressed: bool,
    /// Browser eye of this node.
    pub is_light_bulb_on: bool,
    /// Notes.
    pub notes: String,
    /// Note icon colour.
    pub note_icon_color: NoteIconColors,
    /// Parameters.
    pub parameters: CamParameters,
    /// Assigned tool.
    pub tool: Option<Tool>,
    /// Selected preset id of the tool.
    pub tool_preset_id: Option<String>,
    /// Reference (rest machining) tool.
    pub reference_tool: Option<Tool>,
    #[serde(skip)]
    toolpath: Option<Toolpath>,
    #[serde(skip)]
    pub(crate) face_path: Option<crate::cld::Operation>,
    pub(crate) imported_cld: Option<crate::cld::Operation>,
    #[serde(skip)]
    orientation: Option<(EntityRef, OptimizedOrientationResults)>,
    orientation_settings: OrientationSettings,
    build_settings: Option<BuildSettings>,
    #[serde(skip)]
    build: Option<Build>,
    support_settings: Option<BarSupportSettings>,
    #[serde(skip)]
    supports: Vec<(EntityRef, Mesh)>,
    #[serde(skip)]
    valid: bool,
    #[serde(skip)]
    generated_revision: Option<u64>,
    /// Generation counter value stamped when generation last started.
    #[serde(skip)]
    pub generation_stamp: u64,
    /// Current warning (empty when none).
    #[serde(skip)]
    pub warning: String,
    /// Current error (empty when none).
    #[serde(skip)]
    pub error: String,
    /// Setup models.
    pub models: Vec<EntityRef>,
    /// Setup fixtures.
    pub fixtures: Vec<EntityRef>,
    /// Fixtures enabled.
    pub fixture_enabled: bool,
    /// Stock solids (stock mode `SolidStock`).
    pub stock_solids: Vec<EntityRef>,
    /// Stock mode.
    pub stock_mode: SetupStockModes,
    /// Assigned machine (an entry of the document's machine store).
    pub machine: Option<MachineId>,
    /// Pattern instances (patterns only).
    pub pattern_instances: u32,
    /// Operations of an NC program (operations or containers).
    pub nc_operations: Vec<ObjectId>,
    /// Stock material id chosen through the Sandvik integration (setups).
    pub sandvik_material_id: Option<String>,
    /// Stock material display text chosen through the Sandvik integration (setups).
    pub sandvik_material_text: Option<String>,
    /// The print setting of an additive setup (a copy owned by the setup).
    pub print_setting: Option<crate::additive::print_setting_doc::PrintSetting>,
}

/// Input of a new setup (`SetupInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct SetupInput {
    /// Name (empty: the next default name).
    pub name: String,
    /// Kind.
    pub operation_type: OperationTypes,
    /// Models.
    pub models: Vec<EntityRef>,
    /// Stock mode.
    pub stock_mode: SetupStockModes,
    stock_solids: Vec<EntityRef>,
    /// Fixtures enabled.
    pub fixture_enabled: bool,
    /// Fixtures.
    pub fixtures: Vec<EntityRef>,
    /// Machine.
    pub machine: Option<MachineDefinition>,
    /// Parameters (user defaults applied).
    pub parameters: CamParameters,
    /// Take machine and stock from the preceding setup.
    pub is_using_previous_setup_data: bool,
}

impl SetupInput {
    /// Stock solids.
    #[must_use]
    pub fn stock_solids(&self) -> &[EntityRef] {
        &self.stock_solids
    }

    /// Sets the stock solids; a non-empty list switches the stock mode to solid stock.
    pub fn set_stock_solids(&mut self, solids: Vec<EntityRef>) {
        if !solids.is_empty() {
            self.stock_mode = SetupStockModes::SolidStock;
        }
        self.stock_solids = solids;
    }
}

/// Input of a new operation (`OperationInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct OperationInput {
    strategy: Strategy,
    /// Parameters (user defaults applied).
    pub parameters: CamParameters,
    tool: Option<Tool>,
    tool_preset_id: Option<String>,
    reference_tool: Option<Tool>,
    /// Browser name override (empty: the default name).
    pub display_name: String,
    /// Whether creation also generates.
    pub generation_mode: AutomaticGenerationModes,
}

impl OperationInput {
    /// Strategy name.
    #[must_use]
    pub fn strategy(&self) -> &str {
        self.strategy.name
    }

    /// Sets the tool; its default preset becomes the preset and the tool's values overwrite
    /// the tool parameters.
    pub fn set_tool(&mut self, tool: Tool) {
        apply_tool_parameters(&mut self.parameters, &tool, None);
        self.tool_preset_id = tool.default_preset().map(|p| p.id.clone());
        self.tool = Some(tool);
    }

    /// Sets the preset by id (validated when the operation is created).
    pub fn set_tool_preset_id(&mut self, id: &str) {
        self.tool_preset_id = Some(id.to_string());
        if let Some(t) = &self.tool {
            apply_tool_parameters(&mut self.parameters, t, Some(id));
        }
    }

    /// Sets the reference tool.
    ///
    /// # Errors
    /// Code 3 when the strategy does not support reference tools.
    pub fn set_reference_tool(&mut self, tool: Tool) -> CamResult<()> {
        if !self.strategy.supports_reference_tool() {
            return Err(CamError::bad_call(format!(
                "strategy '{}' does not support a reference tool",
                self.strategy.name
            )));
        }
        self.reference_tool = Some(tool);
        Ok(())
    }

    /// Clear the tool used to calculate remaining material.
    pub fn clear_reference_tool(&mut self) {
        self.reference_tool = None;
    }

    /// Removes the tool and its preset.
    pub fn clear_tool(&mut self) {
        self.tool = None;
        self.tool_preset_id = None;
    }

    /// The tool (`OperationInput.tool`), `None` when none is set.
    #[must_use]
    pub fn tool(&self) -> Option<&Tool> {
        self.tool.as_ref()
    }

    /// The selected preset id of the tool (`OperationInput.toolPreset`).
    #[must_use]
    pub fn tool_preset_id(&self) -> Option<&str> {
        self.tool_preset_id.as_deref()
    }

    /// The reference tool (`OperationInput.referenceTool`); always `None` for a strategy
    /// without reference-tool support.
    #[must_use]
    pub fn reference_tool(&self) -> Option<&Tool> {
        self.reference_tool.as_ref()
    }
}

/// Input of a new NC program (`NCProgramInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct NcProgramInput {
    /// Parameters (`nc_program_*`).
    pub parameters: CamParameters,
    /// Operations or containers to post.
    pub operations: Vec<ObjectId>,
    /// Browser name override.
    pub display_name: String,
}

/// The polling object of a generation request (`GenerateToolpathFuture`). Generation here is
/// synchronous, so the future is complete when returned.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GenerateToolpathFuture {
    /// Operations scheduled.
    pub operations: Vec<ObjectId>,
    /// Operations completed.
    pub number_of_completed: usize,
    /// Tasks (one per scheduled operation).
    pub number_of_tasks: usize,
    /// Tasks completed.
    pub number_of_completed_tasks: usize,
}

impl GenerateToolpathFuture {
    /// Number of operations scheduled.
    #[must_use]
    pub fn number_of_operations(&self) -> usize {
        self.operations.len()
    }

    /// True when every operation finished.
    #[must_use]
    pub fn is_generation_completed(&self) -> bool {
        self.number_of_completed == self.operations.len()
    }
}

/// Setup parameter definitions.
#[must_use]
pub fn setup_parameter_defs() -> Vec<ParameterDef> {
    vec![
        ParameterDef::string("job_programName", "Program name", "1001"),
        ParameterDef::string("job_programComment", "Program comment", ""),
        ParameterDef::length("job_stockOffsetSides", "Stock side offset", "0"),
        ParameterDef::length("job_stockOffsetTop", "Stock top offset", "0"),
        ParameterDef::length("job_stockOffsetBottom", "Stock bottom offset", "0"),
    ]
}

/// Operation parameter definitions shared by every strategy (lengths in mm, feeds in mm/min,
/// heights relative to the stock top except the bottom, which is relative to the model
/// bottom).
#[must_use]
pub fn operation_parameter_defs() -> Vec<ParameterDef> {
    vec![
        ParameterDef::length("tool_diameter", "Tool diameter", "6"),
        ParameterDef::length("stepover", "Stepover", "2"),
        ParameterDef::length("maximumStepdown", "Maximum stepdown", "2"),
        ParameterDef::length("clearanceHeight_offset", "Clearance height", "10"),
        ParameterDef::length("retractHeight_offset", "Retract height", "5"),
        ParameterDef::length("topHeight_offset", "Top height", "0"),
        ParameterDef::length("bottomHeight_offset", "Bottom height", "0"),
        ParameterDef::length("stockToLeave", "Stock to leave", "0"),
        ParameterDef::length("peckDepth", "Peck depth", "0"),
        ParameterDef::float(
            "tool_feedCutting",
            "Cutting feed",
            Fv::LinearVelocityValueType,
            "1000",
        ),
        ParameterDef::float(
            "tool_feedPlunge",
            "Plunge feed",
            Fv::LinearVelocityValueType,
            "333",
        ),
        ParameterDef::float(
            "tool_spindleSpeed",
            "Spindle speed",
            Fv::RotationalVelocityValueType,
            "5000",
        ),
        ParameterDef::geometry("contours", "Contours", ParameterKind::CadContours2d),
    ]
}

/// NC program parameter definitions (`nc_program_*`).
#[must_use]
pub fn nc_program_parameter_defs() -> Vec<ParameterDef> {
    vec![
        ParameterDef::string("nc_program_name", "Name", "1001"),
        ParameterDef::string("nc_program_comment", "Comment", ""),
        ParameterDef::string("nc_program_filename", "File name", "1001"),
        ParameterDef::string("nc_program_output_folder", "Output folder", ""),
        ParameterDef::boolean("nc_program_openInEditor", "Open in editor", true),
        ParameterDef::boolean("nc_program_orderByTool", "Order by tool", false),
        ParameterDef::choice(
            "nc_program_unit",
            "Unit",
            &["DocumentUnit", "Inches", "Millimeters"],
            "DocumentUnit",
        ),
        ParameterDef::string("nc_program_post", "Post", ""),
        ParameterDef::boolean(
            "nc_program_useMachineConfig",
            "Use machine configuration",
            false,
        ),
        ParameterDef::boolean("nc_program_createInBrowser", "Create in browser", true),
        ParameterDef::string("nc_program_nc_extension", "Extension", ".nc"),
    ]
}

fn apply_tool_parameters(p: &mut CamParameters, tool: &Tool, preset_id: Option<&str>) {
    apply_cutter(p, tool);
    let preset = match preset_id {
        Some(id) => tool.preset_by_id(id),
        None => tool.default_preset(),
    };
    if let Some(pr) = preset {
        apply_feeds(p, pr);
    }
}

fn apply_feeds(p: &mut CamParameters, pr: &crate::tool::ToolPreset) {
    let ctx = EditContext::default();
    let g = crate::sim::format::format_g17;
    let _ = p.set_expression("tool_feedCutting", &g(pr.cutting_feed), ctx);
    let _ = p.set_expression("tool_feedPlunge", &g(pr.plunge_feed), ctx);
    let _ = p.set_expression("tool_spindleSpeed", &g(pr.spindle_speed), ctx);
}

fn apply_cutter(p: &mut CamParameters, tool: &Tool) {
    let ctx = EditContext::default();
    let mm = |cm: f64| format!("{}mm", crate::sim::format::format_g17(cm * 10.0));
    let _ = p.set_expression("tool_diameter", &mm(tool.geometry.cutter_diameter), ctx);
    if p.item_by_name("tool_cornerRadius").is_some() {
        let _ = p.set_expression("tool_cornerRadius", &mm(tool.geometry.corner_radius), ctx);
    }
    if p.item_by_name("threadPitch").is_some() {
        let _ = p.set_expression("threadPitch", &mm(tool.geometry.thread_pitch), ctx);
    }
}

/// Parameter views use the same units and feed conversions as operation assignment.
#[must_use]
pub fn cutter_parameters(tool: &Tool) -> CamParameters {
    let mut defs = vec![
        ParameterDef::length("tool_diameter", "Tool diameter", "0"),
        ParameterDef::length("tool_cornerRadius", "Corner radius", "0"),
        ParameterDef::length("threadPitch", "Thread pitch", "0"),
        ParameterDef::integer("tool_number", "Tool number", tool.number),
        ParameterDef::string("tool_description", "Description", &tool.description),
        ParameterDef::string("tool_vendor", "Vendor", &tool.vendor),
    ];
    let mm = |cm: f64| crate::sim::format::format_g17(cm * 10.);
    let geom = &tool.geometry;
    for (name, label, value) in [
        ("tool_fluteLength", "Flute length", geom.flute_length),
        (
            "tool_shoulderLength",
            "Shoulder length",
            geom.shoulder_length,
        ),
        ("tool_overallLength", "Overall length", geom.overall_length),
        ("tool_shaftDiameter", "Shaft diameter", geom.shaft_diameter),
    ] {
        defs.push(ParameterDef::length(name, label, &mm(value)));
    }
    let mut params = CamParameters::new("tool", defs, None);
    apply_cutter(&mut params, tool);
    params
}

/// Feed and speed controls for an individual cutting preset.
#[must_use]
pub fn preset_parameters(preset: &crate::tool::ToolPreset) -> CamParameters {
    let defs = operation_parameter_defs()
        .into_iter()
        .filter(|d| {
            matches!(
                d.name.as_str(),
                "tool_feedCutting" | "tool_feedPlunge" | "tool_spindleSpeed"
            )
        })
        .collect();
    let mut p = CamParameters::new("preset", defs, None);
    apply_feeds(&mut p, preset);
    p
}

/// The CAM product of one document.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug)]
pub struct CamDocument {
    objects: BTreeMap<ObjectId, CamObject>,
    roots: Vec<ObjectId>,
    nc_programs: Vec<ObjectId>,
    next_id: ObjectId,
    /// Generation counter (incremented after every complete generation pass).
    #[serde(skip)]
    pub generation_counter: u64,
    /// The document tool library (copies of every tool used).
    pub tool_library: ToolLibrary,
    /// Stored user defaults of parameters.
    pub user_defaults: UserDefaults,
    /// The user's machining-time preferences (feed ratio, rapid feed in mm/min, tool change
    /// time in s).
    pub machining_time_preferences: MachiningTimeOptions,
    /// Automatic generation preference (for `UserPreference` generation mode).
    pub auto_generate: bool,
    active_setup: Option<ObjectId>,
    /// Setup events in order.
    #[serde(skip)]
    pub events: Vec<SetupEvent>,
    machines: Vec<MachineDefinition>,
    machine_assets: BTreeMap<MachineId, MachineAsset>,
    name_counters: BTreeMap<String, u32>,
    /// The document's nesting: its nestable sources, materials, packagings and nest studies
    /// (absent from documents saved before nesting was stored).
    #[serde(default)]
    pub nesting: crate::nesting::model::NestingAsset,
}

impl Default for CamDocument {
    fn default() -> Self {
        Self::new()
    }
}

fn bad(m: impl Into<String>) -> CamError {
    CamError::bad_call(m)
}

impl CamDocument {
    /// An empty CAM product.
    #[must_use]
    pub fn new() -> Self {
        CamDocument {
            objects: BTreeMap::new(),
            roots: Vec::new(),
            nc_programs: Vec::new(),
            next_id: 1,
            generation_counter: 0,
            tool_library: ToolLibrary::create_empty(),
            user_defaults: UserDefaults::default(),
            machining_time_preferences: MachiningTimeOptions::default(),
            auto_generate: false,
            active_setup: None,
            events: Vec::new(),
            machines: Vec::new(),
            machine_assets: BTreeMap::new(),
            name_counters: BTreeMap::new(),
            nesting: crate::nesting::model::NestingAsset::default(),
        }
    }

    fn alloc(&mut self) -> ObjectId {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    fn blank(
        &mut self,
        kind: ObjectKind,
        name: String,
        strategy: &str,
        parameters: CamParameters,
    ) -> ObjectId {
        let id = self.alloc();
        let mut parameters = parameters;
        parameters.attach();
        self.objects.insert(
            id,
            CamObject {
                id,
                kind,
                name,
                strategy: strategy.to_string(),
                parent: None,
                children: Vec::new(),
                is_protected: false,
                is_optional: false,
                is_suppressed: false,
                is_light_bulb_on: true,
                notes: String::new(),
                note_icon_color: NoteIconColors::Gray,
                parameters,
                tool: None,
                tool_preset_id: None,
                reference_tool: None,
                toolpath: None,
                imported_cld: None,
                face_path: None,
                orientation: None,
                orientation_settings: OrientationSettings::default(),
                build_settings: None,
                build: None,
                support_settings: None,
                supports: Vec::new(),
                valid: false,
                generated_revision: None,
                generation_stamp: 0,
                warning: String::new(),
                error: String::new(),
                models: Vec::new(),
                fixtures: Vec::new(),
                fixture_enabled: false,
                stock_solids: Vec::new(),
                stock_mode: SetupStockModes::RelativeBoxStock,
                machine: None,
                pattern_instances: 1,
                nc_operations: Vec::new(),
                sandvik_material_id: None,
                sandvik_material_text: None,
                print_setting: None,
            },
        );
        id
    }

    /// The object with that id.
    ///
    /// # Errors
    /// Code 3 for an unknown id.
    pub fn object(&self, id: ObjectId) -> CamResult<&CamObject> {
        self.objects
            .get(&id)
            .ok_or_else(|| bad(format!("there is no CAM object with id {id}")))
    }

    pub(crate) fn object_mut(&mut self, id: ObjectId) -> CamResult<&mut CamObject> {
        self.objects
            .get_mut(&id)
            .ok_or_else(|| bad(format!("there is no CAM object with id {id}")))
    }

    // ---------------------------------------------------------------- tree queries

    /// Direct children in browser order.
    ///
    /// # Errors
    /// Code 3 for an unknown id.
    pub fn children(&self, id: ObjectId) -> CamResult<&[ObjectId]> {
        Ok(&self.object(id)?.children)
    }

    /// The parent container (`None` for top-level setups, setup groups and NC programs).
    ///
    /// # Errors
    /// Code 3 for an unknown id.
    pub fn parent(&self, id: ObjectId) -> CamResult<Option<ObjectId>> {
        Ok(self.object(id)?.parent)
    }

    /// The owning setup (`parentSetup`): a setup is its own setup, an NC program has none.
    ///
    /// # Errors
    /// Code 3 for an unknown id; code 2 for a setup group, which has no setup above it.
    pub fn parent_setup(&self, id: ObjectId) -> CamResult<Option<ObjectId>> {
        match self.object(id)?.kind {
            ObjectKind::NcProgram => return Ok(None),
            ObjectKind::SetupGroup(_) => {
                return Err(CamError::internal("a setup group is not inside a setup"));
            }
            _ => {}
        }
        let mut cur = Some(id);
        while let Some(c) = cur {
            let o = self.object(c)?;
            if matches!(o.kind, ObjectKind::Setup(_)) {
                return Ok(Some(c));
            }
            cur = o.parent;
        }
        Ok(None)
    }

    /// The machine of an object (setups, setup groups, NC programs).
    #[must_use]
    pub fn machine(&self, id: ObjectId) -> Option<&MachineDefinition> {
        self.objects.get(&id)?.machine.map(|m| &self.machines[m])
    }

    /// Retrieve an editable snapshot of a stored machine and its design bindings.
    pub fn machine_asset(&self, id: MachineId) -> Result<MachineAsset, BuilderError> {
        if let Some(asset) = self.machine_assets.get(&id) {
            return Ok(asset.clone());
        }
        MachineAsset::new(self.machines.get(id).ok_or(BuilderError::Machine)?.clone())
    }

    /// Store a new asset or replace a shared machine, invalidating dependent paths.
    /// Validate before changing either the machine list or the model bindings.
    pub fn save_machine_asset(
        &mut self,
        id: Option<MachineId>,
        asset: MachineAsset,
        model: &dyn DesignModel,
    ) -> Result<MachineId, BuilderError> {
        asset.validate_model(model)?;
        let machine = asset.definition().clone();
        let index = if let Some(index) = id {
            let old = self.machines.get_mut(index).ok_or(BuilderError::Machine)?;
            if old != &machine {
                *old = machine;
                let roots: Vec<_> = self
                    .objects
                    .values()
                    .filter(|o| o.machine == Some(index))
                    .map(|o| o.id)
                    .collect();
                for op in self.expand(&roots) {
                    if let Some(o) = self.objects.get_mut(&op) {
                        o.valid = false;
                    }
                }
            }
            index
        } else {
            self.machines.push(machine);
            self.machines.len() - 1
        };
        self.machine_assets.insert(index, asset);
        Ok(index)
    }

    fn store_machine(&mut self, m: Option<MachineDefinition>) -> Option<MachineId> {
        let m = m?;
        self.machines.push(m);
        Some(self.machines.len() - 1)
    }

    fn additive_ready(&self, id: ObjectId) -> bool {
        self.parent_setup(id)
            .ok()
            .flatten()
            .and_then(|s| self.machine(s))
            .is_some_and(MachineDefinition::is_additive_capable)
    }

    fn setup_type_of(&self, id: ObjectId) -> Option<OperationTypes> {
        let s = self.parent_setup(id).ok()??;
        match self.objects.get(&s)?.kind {
            ObjectKind::Setup(t) => Some(t),
            _ => None,
        }
    }

    /// All setups in browser order (setups inside groups included).
    #[must_use]
    pub fn setups(&self) -> Vec<ObjectId> {
        let mut out = Vec::new();
        for &r in &self.roots {
            match self.objects[&r].kind {
                ObjectKind::Setup(_) => out.push(r),
                ObjectKind::SetupGroup(_) => out.extend(self.objects[&r].children.iter().copied()),
                _ => {}
            }
        }
        out
    }

    /// The ids of the nest sheets' manufacturing models that setups machine, cut from or hold
    /// parts with.
    #[must_use]
    pub fn sheet_models_in_use(&self) -> std::collections::BTreeSet<String> {
        self.objects
            .values()
            .flat_map(|o| o.models.iter().chain(&o.stock_solids).chain(&o.fixtures))
            .filter_map(crate::model::sheet_model_of)
            .map(str::to_owned)
            .collect()
    }

    fn by_name(&self, ids: &[ObjectId], name: &str) -> CamResult<ObjectId> {
        if name.is_empty() {
            return Err(bad("the name is empty"));
        }
        ids.iter()
            .copied()
            .find(|i| self.objects[i].name == name)
            .ok_or_else(|| CamError::internal(format!("no object is named {name}")))
    }

    /// `Setups.itemByName`: the first setup with that name.
    ///
    /// # Errors
    /// Code 3 for an empty name; code 2 when no setup has the name.
    pub fn setup_by_name(&self, name: &str) -> CamResult<ObjectId> {
        self.by_name(&self.setups(), name)
    }

    /// `SetupGroups.itemByName`: the first setup group with that name.
    ///
    /// # Errors
    /// Code 3 for an empty name; code 2 when no group has the name.
    pub fn setup_group_by_name(&self, name: &str) -> CamResult<ObjectId> {
        self.by_name(&self.setup_groups(), name)
    }

    fn by_operation_id(ids: &[ObjectId], id: ObjectId) -> CamResult<ObjectId> {
        if id < 0 {
            return Err(bad("the operation id is negative"));
        }
        ids.iter()
            .copied()
            .find(|&i| i == id)
            .ok_or_else(|| CamError::internal(format!("no object has the operation id {id}")))
    }

    /// `Setups.itemByOperationId`.
    ///
    /// # Errors
    /// Code 3 for a negative id; code 2 when no setup has the id.
    pub fn setup_by_operation_id(&self, id: ObjectId) -> CamResult<ObjectId> {
        Self::by_operation_id(&self.setups(), id)
    }

    /// `SetupGroups.itemByOperationId`.
    ///
    /// # Errors
    /// Code 3 for a negative id; code 2 when no setup group has the id.
    pub fn setup_group_by_operation_id(&self, id: ObjectId) -> CamResult<ObjectId> {
        Self::by_operation_id(&self.setup_groups(), id)
    }

    /// `Operations.itemByName`: the first operation directly under `container` with that name.
    ///
    /// # Errors
    /// Code 3 for an unknown container or an empty name; code 2 when no operation there has
    /// the name.
    pub fn operation_by_name(&self, container: ObjectId, name: &str) -> CamResult<ObjectId> {
        let ops: Vec<ObjectId> = self
            .object(container)?
            .children
            .iter()
            .copied()
            .filter(|c| self.objects[c].kind == ObjectKind::Operation)
            .collect();
        self.by_name(&ops, name)
    }

    /// Top-level setup groups.
    #[must_use]
    pub fn setup_groups(&self) -> Vec<ObjectId> {
        self.roots
            .iter()
            .copied()
            .filter(|r| matches!(self.objects[r].kind, ObjectKind::SetupGroup(_)))
            .collect()
    }

    /// NC programs in order.
    #[must_use]
    pub fn nc_programs(&self) -> &[ObjectId] {
        &self.nc_programs
    }

    /// Every operation below `root` (or in the document) in tree order.
    #[must_use]
    pub fn all_operations(&self, root: Option<ObjectId>) -> Vec<ObjectId> {
        let mut out = Vec::new();
        let starts: Vec<ObjectId> = match root {
            Some(r) => vec![r],
            None => self.roots.clone(),
        };
        for s in starts {
            self.collect_ops(s, &mut out);
        }
        out
    }

    fn collect_ops(&self, id: ObjectId, out: &mut Vec<ObjectId>) {
        let Some(o) = self.objects.get(&id) else {
            return;
        };
        if o.kind == ObjectKind::Operation {
            out.push(id);
        }
        for &c in &o.children {
            self.collect_ops(c, out);
        }
    }

    /// Every machine of the document's machine store, in store order (`CAM.allMachines`):
    /// setups sharing a stored machine give one entry.
    #[must_use]
    pub fn all_machines(&self) -> &[MachineDefinition] {
        &self.machines
    }

    fn ancestors(&self, id: ObjectId) -> Vec<ObjectId> {
        let mut out = Vec::new();
        let mut cur = self.objects.get(&id).and_then(|o| o.parent);
        while let Some(c) = cur {
            out.push(c);
            cur = self.objects.get(&c).and_then(|o| o.parent);
        }
        out
    }

    /// Protected by its own flag or an ancestor's.
    #[must_use]
    pub fn is_effectively_protected(&self, id: ObjectId) -> bool {
        std::iter::once(id)
            .chain(self.ancestors(id))
            .any(|i| self.objects.get(&i).is_some_and(|o| o.is_protected))
    }

    /// Suppressed by its own flag or an ancestor's.
    #[must_use]
    pub fn is_effectively_suppressed(&self, id: ObjectId) -> bool {
        std::iter::once(id)
            .chain(self.ancestors(id))
            .any(|i| self.objects.get(&i).is_some_and(|o| o.is_suppressed))
    }

    /// Visible: its own and every ancestor's light bulb is on.
    #[must_use]
    pub fn is_visible(&self, id: ObjectId) -> bool {
        std::iter::once(id)
            .chain(self.ancestors(id))
            .all(|i| self.objects.get(&i).is_some_and(|o| o.is_light_bulb_on))
    }

    /// Pattern instances an operation is repeated (product over its pattern ancestors).
    #[must_use]
    pub fn instances_of(&self, id: ObjectId) -> u32 {
        self.ancestors(id)
            .iter()
            .filter_map(|a| self.objects.get(a))
            .filter(|o| o.kind == ObjectKind::Pattern)
            .map(|o| o.pattern_instances.max(1))
            .product()
    }

    fn all_names(&self) -> impl Iterator<Item = &str> {
        self.objects.values().map(|o| o.name.as_str())
    }

    fn is_name_used(&self, name: &str) -> bool {
        self.all_names().any(|n| n == name)
    }

    /// The next default name for a kind: its title and a per-kind counter that starts at 1
    /// and only goes up (it lives with the open document, not in the file). Names already
    /// taken are skipped, each using up a number, for at most 25 tries.
    fn next_default_name(&mut self, key: &str, title: &str) -> String {
        let mut name = String::new();
        for _ in 0..25 {
            let c = self.name_counters.entry(key.to_string()).or_insert(0);
            *c += 1;
            name = format!("{title}{c}");
            if !self.is_name_used(&name) {
                break;
            }
        }
        name
    }

    /// The name a rename stores (`name` setter): `name` when no other object uses it,
    /// otherwise the first free of `name1` to `name25`, otherwise `name` itself.
    #[must_use]
    pub fn unique_rename(&self, id: ObjectId, name: &str) -> String {
        let used = |n: &str| self.objects.values().any(|o| o.id != id && o.name == n);
        if !used(name) {
            return name.to_string();
        }
        (1..=25)
            .map(|i| format!("{name}{i}"))
            .find(|n| !used(n))
            .unwrap_or_else(|| name.to_string())
    }

    /// The name of a copy: a free or empty name is kept; a name ending in `(N)` counts up
    /// from `N + 1`; any other name gets ` (2)`, ` (3)`, ...
    #[must_use]
    pub fn copy_name(&self, name: &str) -> String {
        if name.is_empty() || !self.is_name_used(name) {
            return name.to_string();
        }
        let numbered = name.strip_suffix(')').and_then(|head| {
            let open = head.rfind('(')?;
            let n: u64 = head[open + 1..].parse().ok()?;
            Some((&name[..open], n))
        });
        match numbered {
            Some((prefix, n)) => (n + 1..)
                .map(|i| format!("{prefix}({i})"))
                .find(|c| !self.is_name_used(c))
                .unwrap_or_default(),
            None => (2..)
                .map(|i| format!("{name} ({i})"))
                .find(|c| !self.is_name_used(c))
                .unwrap_or_default(),
        }
    }

    // ---------------------------------------------------------------- setups

    /// A new setup input of a kind, with user defaults applied.
    #[must_use]
    pub fn create_setup_input(&self, operation_type: OperationTypes) -> SetupInput {
        SetupInput {
            name: String::new(),
            operation_type,
            models: Vec::new(),
            stock_mode: SetupStockModes::RelativeBoxStock,
            stock_solids: Vec::new(),
            fixture_enabled: false,
            fixtures: Vec::new(),
            machine: None,
            parameters: CamParameters::new(
                "setup",
                {
                    let mut defs = setup_parameter_defs();
                    if operation_type == OperationTypes::MillingOperation {
                        for d in &mut defs {
                            if matches!(
                                d.name.as_str(),
                                "job_stockOffsetTop" | "job_stockOffsetSides"
                            ) {
                                d.default_expression = "1mm".into();
                            }
                        }
                    }
                    defs
                },
                Some(&self.user_defaults),
            ),
            is_using_previous_setup_data: false,
        }
    }

    fn make_setup(&mut self, input: SetupInput) -> ObjectId {
        let name = if input.name.is_empty() {
            self.next_default_name("setup", "Setup")
        } else {
            input.name.clone()
        };
        let previous = self.setups().last().copied();
        let id = self.blank(
            ObjectKind::Setup(input.operation_type),
            name,
            "setup",
            input.parameters,
        );
        let (prev_machine, prev_mode) = match previous.and_then(|p| self.objects.get(&p)) {
            Some(p) if input.is_using_previous_setup_data => {
                (p.machine, Some(SetupStockModes::PreviousSetupStock))
            }
            _ => (None, None),
        };
        let machine = match input.machine {
            Some(m) => self.store_machine(Some(m)),
            None => prev_machine,
        };
        let o = self.objects.get_mut(&id).expect("just inserted");
        o.machine = machine;
        o.models = input.models;
        o.stock_mode = prev_mode.unwrap_or(input.stock_mode);
        o.stock_solids = input.stock_solids;
        o.fixture_enabled = input.fixture_enabled;
        o.fixtures = input.fixtures;
        if input.operation_type == OperationTypes::AdditiveOperation {
            for t in [
                CAMAdditiveContainerTypes::BodyPresetCAMAdditiveContainerType,
                CAMAdditiveContainerTypes::AdditiveProcessSimulationCAMAdditiveContainerType,
            ] {
                self.add_additive_container(id, t).expect("setup exists");
            }
        }
        id
    }

    /// Creates a setup at the end of the setups (`Setups.add`).
    ///
    /// # Errors
    /// Code 3 for an additive setup without a machine.
    pub fn add_setup(&mut self, input: SetupInput) -> CamResult<ObjectId> {
        if input.operation_type == OperationTypes::AdditiveOperation && input.machine.is_none() {
            return Err(bad("an additive setup needs a machine"));
        }
        let id = self.make_setup(input);
        self.roots.push(id);
        self.events.push(SetupEvent {
            kind: SetupEventKind::Created,
            setup: id,
        });
        Ok(id)
    }

    /// Creates a setup group; the listed setups move into it (`SetupGroups.addGroup`).
    ///
    /// # Errors
    /// Code 3 for an additive group or additive setups, or an id that is not a top-level
    /// setup.
    pub fn add_setup_group(
        &mut self,
        name: &str,
        operation_type: OperationTypes,
        setups: &[ObjectId],
        machine: Option<MachineDefinition>,
    ) -> CamResult<ObjectId> {
        if operation_type == OperationTypes::AdditiveOperation {
            return Err(bad("setup groups are not available for additive setups"));
        }
        for s in setups {
            match self.object(*s)?.kind {
                ObjectKind::Setup(OperationTypes::AdditiveOperation) => {
                    return Err(bad("additive setups cannot be grouped"));
                }
                ObjectKind::Setup(_) if self.roots.contains(s) => {}
                _ => return Err(bad(format!("object {s} is not an ungrouped setup"))),
            }
        }
        let name = if name.is_empty() {
            self.next_default_name("setupgroup", "Setup Group")
        } else {
            name.to_string()
        };
        let machine = self.store_machine(machine);
        let params = CamParameters::new("setup", setup_parameter_defs(), Some(&self.user_defaults));
        let g = self.blank(
            ObjectKind::SetupGroup(operation_type),
            name,
            "setupgroup",
            params,
        );
        let pos = setups
            .iter()
            .filter_map(|s| self.roots.iter().position(|r| r == s))
            .min()
            .unwrap_or(self.roots.len());
        self.roots.retain(|r| !setups.contains(r));
        self.roots.insert(pos.min(self.roots.len()), g);
        for s in setups {
            self.objects.get_mut(s).expect("checked").parent = Some(g);
        }
        let o = self.objects.get_mut(&g).expect("inserted");
        o.children = setups.to_vec();
        o.machine = machine;
        Ok(g)
    }

    /// `SetupGroup.addSetup`: does nothing and returns false.
    #[must_use]
    pub fn setup_group_add_setup(&mut self, _group: ObjectId, _setup: ObjectId) -> bool {
        false
    }

    /// `SetupGroup.removeSetup`: does nothing and returns false.
    #[must_use]
    pub fn setup_group_remove_setup(&mut self, _group: ObjectId, _setup: ObjectId) -> bool {
        false
    }

    /// Makes a setup (or folder, or group) the active container, with the deactivation and
    /// activation events.
    ///
    /// # Errors
    /// Code 3 for an object that is not a container.
    pub fn activate(&mut self, id: ObjectId) -> CamResult<bool> {
        if !self.object(id)?.kind.is_container() {
            return Err(bad("only setups, groups and folders can be activated"));
        }
        if self.active_setup == Some(id) {
            return Ok(true);
        }
        if let Some(old) = self.active_setup {
            for kind in [SetupEventKind::Deactivating, SetupEventKind::Deactivated] {
                self.events.push(SetupEvent { kind, setup: old });
            }
        }
        self.events.push(SetupEvent {
            kind: SetupEventKind::Activating,
            setup: id,
        });
        self.active_setup = Some(id);
        self.events.push(SetupEvent {
            kind: SetupEventKind::Activated,
            setup: id,
        });
        Ok(true)
    }

    /// The active container.
    #[must_use]
    pub fn active(&self) -> Option<ObjectId> {
        self.active_setup
    }

    // ---------------------------------------------------------------- containers

    fn check_container(&self, id: ObjectId) -> CamResult<()> {
        match self.object(id)?.kind {
            ObjectKind::Setup(_) | ObjectKind::Folder | ObjectKind::Pattern => Ok(()),
            _ => Err(bad("the target is not a setup, folder or pattern")),
        }
    }

    fn attach_child(&mut self, parent: ObjectId, child: ObjectId, at: Option<usize>) {
        self.objects.get_mut(&child).expect("child").parent = Some(parent);
        let p = self.objects.get_mut(&parent).expect("parent");
        match at {
            Some(i) => p.children.insert(i.min(p.children.len()), child),
            None => p.children.push(child),
        }
    }

    /// Creates a folder at the end of a container (`CAMFolders.addFolder`).
    ///
    /// # Errors
    /// Code 3 when a folder with that name exists or the target is not a container.
    pub fn add_folder(&mut self, container: ObjectId, name: &str) -> CamResult<ObjectId> {
        self.check_container(container)?;
        if self
            .objects
            .values()
            .any(|o| o.kind == ObjectKind::Folder && o.name == name)
        {
            return Err(bad(format!("a folder named '{name}' already exists")));
        }
        let name = if name.is_empty() {
            self.next_default_name("folder", "Folder")
        } else {
            name.to_string()
        };
        let params = CamParameters::new("folder", Vec::new(), None);
        let id = self.blank(ObjectKind::Folder, name, "folder", params);
        self.attach_child(container, id, None);
        Ok(id)
    }

    /// Creates a pattern with a number of instances at the end of a container.
    ///
    /// # Errors
    /// Code 3 when the target is not a container.
    pub fn add_pattern(
        &mut self,
        container: ObjectId,
        name: &str,
        instances: u32,
    ) -> CamResult<ObjectId> {
        self.check_container(container)?;
        let name = if name.is_empty() {
            self.next_default_name("pattern", "Pattern")
        } else {
            name.to_string()
        };
        let params = CamParameters::new("pattern", Vec::new(), None);
        let id = self.blank(ObjectKind::Pattern, name, "pattern", params);
        self.objects.get_mut(&id).expect("new").pattern_instances = instances.max(1);
        self.attach_child(container, id, None);
        Ok(id)
    }

    /// Adds an additive container of a type to an additive setup.
    ///
    /// # Errors
    /// Code 3 when the setup is not additive or already has that container.
    pub fn add_additive_container(
        &mut self,
        setup: ObjectId,
        t: CAMAdditiveContainerTypes,
    ) -> CamResult<ObjectId> {
        if self.object(setup)?.kind != ObjectKind::Setup(OperationTypes::AdditiveOperation) {
            return Err(bad("additive containers belong to additive setups"));
        }
        if self.additive_container_by_type(setup, t)?.is_some() {
            return Err(bad("the setup already has that container"));
        }
        let name = match t {
            CAMAdditiveContainerTypes::SupportCAMAdditiveContainerType => "Supports",
            CAMAdditiveContainerTypes::OptimizedOrientationCAMAdditiveContainerType => {
                "Orientations"
            }
            CAMAdditiveContainerTypes::BodyPresetCAMAdditiveContainerType => "Body presets",
            CAMAdditiveContainerTypes::AdditiveProcessSimulationCAMAdditiveContainerType => {
                "Process simulation"
            }
        };
        let params = CamParameters::new("container", Vec::new(), None);
        let id = self.blank(
            ObjectKind::AdditiveContainer(t),
            name.to_string(),
            "container",
            params,
        );
        self.attach_child(setup, id, None);
        Ok(id)
    }

    /// The additive container of a type (`None` when absent or the setup is not additive).
    ///
    /// # Errors
    /// Code 3 for an unknown id.
    pub fn additive_container_by_type(
        &self,
        setup: ObjectId,
        t: CAMAdditiveContainerTypes,
    ) -> CamResult<Option<ObjectId>> {
        Ok(self
            .object(setup)?
            .children
            .iter()
            .copied()
            .find(|c| self.objects[c].kind == ObjectKind::AdditiveContainer(t)))
    }

    // ---------------------------------------------------------------- operations

    /// A new operation input for a strategy (`Operations.createInput`).
    ///
    /// # Errors
    /// Code 3 for an unknown or container strategy.
    pub fn create_operation_input(&self, strategy: &str) -> CamResult<OperationInput> {
        let s = Strategy::from_name(strategy)?;
        if s.is_container() {
            return Err(bad(format!("'{strategy}' is not an operation strategy")));
        }
        let mut defs = operation_parameter_defs();
        if matches!(
            s.name,
            "parallel"
                | "spiral"
                | "radial"
                | "contour3d"
                | "pocket_clearing"
                | "adaptive"
                | "turning_profile"
                | "turning_profile_finishing"
                | "turning_profile_roughing"
        ) {
            defs.push(ParameterDef::length("tolerance", "Tolerance", "0.01"));
        }
        if s.name == "thread" {
            defs.push(ParameterDef::length("threadPitch", "Thread pitch", "0"));
        }
        if s.name == "face" {
            for d in &mut defs {
                match d.name.as_str(){
                    "stepover"=>d.default_expression="Math.max(0.7 * (tool_diameter - tool_cornerRadius * 2); 0.05 * tool_diameter)".into(),
                    "maximumStepdown"=>d.default_expression="1mm".into(),
                    _=>{}
                }
            }
            defs.extend([
                ParameterDef::length("tool_cornerRadius", "Corner radius", "0"),
                ParameterDef::length("tolerance", "Tolerance", "0.01"),
                ParameterDef::float(
                    "passExtension",
                    "Pass extension",
                    Fv::LengthValueType,
                    "tool_diameter / 2 + tolerance",
                ),
                ParameterDef::float(
                    "entry_verticalRadius",
                    "Entry radius",
                    Fv::LengthValueType,
                    "tool_diameter * 0.1",
                ),
                ParameterDef::float(
                    "exit_verticalRadius",
                    "Exit radius",
                    Fv::LengthValueType,
                    "entry_verticalRadius",
                ),
                ParameterDef::boolean("useMultipleDepths", "Multiple depths", false),
            ]);
        }
        Ok(OperationInput {
            strategy: s,
            parameters: CamParameters::new(s.name, defs, Some(&self.user_defaults)),
            tool: None,
            tool_preset_id: None,
            reference_tool: None,
            display_name: String::new(),
            generation_mode: AutomaticGenerationModes::SkipGeneration,
        })
    }

    /// Creates an operation at the end of a container (`Operations.add`).
    ///
    /// # Errors
    /// Code 3 when the container is not inside a setup, the strategy is not allowed by the
    /// setup type, or the tool preset id is empty or not one of the tool's presets.
    pub fn add_operation(
        &mut self,
        container: ObjectId,
        input: OperationInput,
        model: &dyn DesignModel,
    ) -> CamResult<ObjectId> {
        let target = self.object(container)?.kind;
        if !matches!(
            target,
            ObjectKind::Setup(_)
                | ObjectKind::Folder
                | ObjectKind::Pattern
                | ObjectKind::AdditiveContainer(_)
        ) {
            return Err(bad("operations go into a setup, folder or pattern"));
        }
        let setup_type = self
            .setup_type_of(container)
            .ok_or_else(|| bad("the container is not inside a setup"))?;
        if !input
            .strategy
            .is_allowed_in(setup_type, self.additive_ready(container))
        {
            return Err(bad(format!(
                "strategy '{}' is not allowed in this kind of setup",
                input.strategy.name
            )));
        }
        if let (Some(tool), Some(pid)) = (&input.tool, &input.tool_preset_id)
            && (pid.is_empty() || tool.preset_by_id(pid).is_none())
        {
            return Err(bad("the tool preset is not one of the tool's presets"));
        }
        let name = if input.display_name.is_empty() {
            if input.strategy.is_named_without_number() {
                input.strategy.title.to_string()
            } else {
                self.next_default_name(input.strategy.name, input.strategy.title)
            }
        } else {
            input.display_name.clone()
        };
        let id = self.blank(
            ObjectKind::Operation,
            name,
            input.strategy.name,
            input.parameters,
        );
        for t in input.tool.iter().chain(input.reference_tool.iter()) {
            self.remember_tool(t);
        }
        {
            let o = self.objects.get_mut(&id).expect("new");
            o.tool = input.tool;
            o.tool_preset_id = input.tool_preset_id;
            o.reference_tool = input.reference_tool;
        }
        self.attach_child(container, id, None);
        let generate_now = match input.generation_mode {
            AutomaticGenerationModes::ForceGeneration => true,
            AutomaticGenerationModes::SkipGeneration => false,
            _ => self.auto_generate,
        };
        if generate_now {
            self.generate_ids(&[id], false, model);
        }
        Ok(id)
    }

    /// Strategies allowed in a container's setup (`Operations.compatibleStrategies`).
    ///
    /// # Errors
    /// Code 3 when the container is not inside a setup.
    pub fn compatible_strategies(&self, container: ObjectId) -> CamResult<Vec<Strategy>> {
        let t = self
            .setup_type_of(container)
            .ok_or_else(|| bad("the container is not inside a setup"))?;
        Ok(crate::strategy::compatible_strategies(
            t,
            self.additive_ready(container),
        ))
    }

    fn remember_tool(&mut self, t: &Tool) {
        if self.tool_library.tool_by_guid(&t.guid).is_none() {
            self.tool_library.add(t.clone());
        }
    }

    /// Assigns a tool (`Operation.tool`): the tool is added to the document library, its
    /// default preset becomes the preset and the toolpath is invalidated.
    ///
    /// # Errors
    /// Code 3 when `id` is not an operation.
    pub fn set_tool(&mut self, id: ObjectId, tool: Tool) -> CamResult<()> {
        self.require_operation(id)?;
        if self.is_effectively_protected(id) {
            return Err(bad("the operation is protected"));
        }
        self.remember_tool(&tool);
        let o = self.object_mut(id)?;
        apply_tool_parameters(&mut o.parameters, &tool, None);
        o.tool_preset_id = tool.default_preset().map(|p| p.id.clone());
        o.tool = Some(tool);
        o.valid = false;
        Ok(())
    }

    /// Selects a preset of the assigned tool (`Operation.toolPresetId`).
    ///
    /// # Errors
    /// Code 3 without a tool, or for an id that is not one of its presets.
    pub fn set_tool_preset_id(&mut self, id: ObjectId, preset: &str) -> CamResult<()> {
        self.require_operation(id)?;
        if self.is_effectively_protected(id) {
            return Err(bad("the operation is protected"));
        }
        let o = self.object_mut(id)?;
        let tool = o
            .tool
            .clone()
            .ok_or_else(|| bad("the operation has no tool"))?;
        if preset.is_empty() || tool.preset_by_id(preset).is_none() {
            return Err(bad("the preset is not one of the tool's presets"));
        }
        apply_tool_parameters(&mut o.parameters, &tool, Some(preset));
        o.tool_preset_id = Some(preset.to_string());
        o.valid = false;
        Ok(())
    }

    /// Removes the tool and preset (`Operation.clearTool`).
    ///
    /// # Errors
    /// Code 3 when `id` is not an operation.
    pub fn clear_tool(&mut self, id: ObjectId) -> CamResult<bool> {
        self.require_operation(id)?;
        if self.is_effectively_protected(id) {
            return Err(bad("the operation is protected"));
        }
        let o = self.object_mut(id)?;
        o.tool = None;
        o.tool_preset_id = None;
        o.valid = false;
        Ok(true)
    }

    /// Sets the reference tool.
    ///
    /// # Errors
    /// Code 3 when the strategy does not support one.
    pub fn set_reference_tool(&mut self, id: ObjectId, tool: Tool) -> CamResult<()> {
        self.require_operation(id)?;
        if self.is_effectively_protected(id) {
            return Err(bad("the operation is protected"));
        }
        let s = Strategy::from_name(&self.object(id)?.strategy)?;
        if !s.supports_reference_tool() {
            return Err(bad("the strategy does not support a reference tool"));
        }
        self.remember_tool(&tool);
        let o = self.object_mut(id)?;
        o.reference_tool = Some(tool);
        o.valid = false;
        Ok(())
    }

    /// Clear the reference tool and invalidate the rest machining path.
    ///
    /// # Errors
    /// The operation must exist and be editable.
    pub fn clear_reference_tool(&mut self, id: ObjectId) -> CamResult<bool> {
        self.require_operation(id)?;
        if self.is_effectively_protected(id) {
            return Err(bad("the operation is protected"));
        }
        let op = self.object_mut(id)?;
        if op.reference_tool.take().is_some() {
            op.valid = false;
        }
        Ok(true)
    }

    /// Apply an edited document cutter to every operation using its identifier.
    ///
    /// # Errors
    /// Unknown tool, protected use, or a missing selected preset when updating feeds.
    pub fn update_tool(&mut self, tool: Tool, feeds: bool) -> CamResult<()> {
        let matches = |t: &Tool| t.guid == tool.guid;
        let mut uses = Vec::new();
        for id in self.all_operations(None) {
            let op = self.object(id)?;
            let cutter = op.tool.as_ref().is_some_and(matches);
            let reference = op.reference_tool.as_ref().is_some_and(matches);
            if !cutter && !reference {
                continue;
            }
            if self.is_effectively_protected(id) {
                return Err(bad("the operation is protected"));
            }
            if cutter
                && feeds
                && op
                    .tool_preset_id
                    .as_deref()
                    .is_some_and(|p| tool.preset_by_id(p).is_none())
            {
                return Err(bad("missing selected tool preset"));
            }
            uses.push((id, cutter, reference));
        }
        self.tool_library.replace_matching(tool.clone())?;
        for (id, cutter, reference) in uses {
            let op = self.objects.get_mut(&id).expect("checked operation");
            if cutter {
                if !feeds
                    && op
                        .tool_preset_id
                        .as_deref()
                        .is_some_and(|p| tool.preset_by_id(p).is_none())
                {
                    op.tool_preset_id = None;
                }
                if feeds {
                    apply_tool_parameters(&mut op.parameters, &tool, op.tool_preset_id.as_deref());
                } else {
                    apply_cutter(&mut op.parameters, &tool);
                }
                op.tool = Some(tool.clone());
            }
            if reference {
                op.reference_tool = Some(tool.clone());
            }
            op.valid = false;
        }
        Ok(())
    }

    fn require_operation(&self, id: ObjectId) -> CamResult<()> {
        if self.object(id)?.kind == ObjectKind::Operation {
            Ok(())
        } else {
            Err(bad(format!("object {id} is not an operation")))
        }
    }

    /// Sets a parameter expression of an object (`CAMParameter.expression`): refused for an
    /// effectively protected owner; a change invalidates the toolpath.
    ///
    /// # Errors
    /// The parameter setter's code 3 checks.
    pub fn set_parameter_expression(
        &mut self,
        id: ObjectId,
        name: &str,
        expression: &str,
    ) -> CamResult<()> {
        self.edit_parameter(id, name, |p, ctx| p.set_expression(name, expression, ctx))
    }

    /// Sets a typed parameter value of an object (`ParameterValue.value`): written back as an
    /// expression in the value type's base unit, with the checks and invalidation of
    /// [`CamDocument::set_parameter_expression`].
    ///
    /// # Errors
    /// The parameter setter's code 3 checks, and code 3 for a value of the wrong kind.
    pub fn set_parameter_value(
        &mut self,
        id: ObjectId,
        name: &str,
        value: crate::params::ParameterValue,
    ) -> CamResult<()> {
        self.edit_parameter(id, name, |p, ctx| p.set_value(name, value, ctx))
    }

    /// Runs one parameter edit with the owner's protection and parent tables; the toolpath is
    /// invalidated when the edit succeeded or stored a new expression.
    /// Evaluate an attached parameter with the same parent tables used
    /// when its operation is generated.
    ///
    /// # Errors
    /// Unknown object or parameter, or the expression cannot be evaluated.
    pub fn parameter_value(
        &self,
        id: ObjectId,
        name: &str,
    ) -> CamResult<crate::params::ParameterValue> {
        let parents = self.parent_tables(id);
        self.object(id)?
            .parameters
            .evaluate(name, &parents.iter().collect::<Vec<_>>())
    }

    fn edit_parameter(
        &mut self,
        id: ObjectId,
        name: &str,
        edit: impl FnOnce(&mut CamParameters, EditContext<'_>) -> CamResult<()>,
    ) -> CamResult<()> {
        let protected = self.is_effectively_protected(id);
        let parents = self.parent_tables(id);
        let parent_refs: Vec<&crate::expr::table::Table> = parents.iter().collect();
        let o = self
            .objects
            .get_mut(&id)
            .ok_or_else(|| bad("unknown object"))?;
        let before = o
            .parameters
            .item_by_name(name)
            .map(|p| p.expression().to_string());
        let r = edit(
            &mut o.parameters,
            EditContext {
                owner_protected: protected,
                parents: &parent_refs,
            },
        );
        let after = o
            .parameters
            .item_by_name(name)
            .map(|p| p.expression().to_string());
        if r.is_ok() || before != after {
            o.valid = false;
        }
        r
    }

    fn parent_tables(&self, id: ObjectId) -> Vec<crate::expr::table::Table> {
        self.ancestors(id)
            .iter()
            .filter_map(|a| self.objects.get(a))
            .map(|o| o.parameters.table().clone())
            .collect()
    }

    // ---------------------------------------------------------------- flags

    fn check_flag_target(&self, id: ObjectId) -> CamResult<()> {
        let o = self.object(id)?;
        if matches!(o.kind, ObjectKind::AdditiveContainer(_)) && o.children.is_empty() {
            return Err(bad("an empty additive container has no flags to set"));
        }
        Ok(())
    }

    /// Sets the protected flag.
    ///
    /// # Errors
    /// Code 3 for an empty additive container or a body-preset container (or a folder in
    /// one).
    pub fn set_protected(&mut self, id: ObjectId, v: bool) -> CamResult<()> {
        self.check_flag_target(id)?;
        let body_preset = std::iter::once(id).chain(self.ancestors(id)).any(|i| {
            self.objects[&i].kind
                == ObjectKind::AdditiveContainer(
                    CAMAdditiveContainerTypes::BodyPresetCAMAdditiveContainerType,
                )
        });
        if body_preset {
            return Err(bad("body presets cannot be protected"));
        }
        self.object_mut(id)?.is_protected = v;
        Ok(())
    }

    /// Whether the object can be suppressed (`isSuppressible`).
    #[must_use]
    pub fn is_suppressible(&self, id: ObjectId) -> bool {
        let Some(o) = self.objects.get(&id) else {
            return false;
        };
        match o.kind {
            ObjectKind::NcProgram | ObjectKind::Setup(OperationTypes::AdditiveOperation) => false,
            ObjectKind::Operation => {
                Strategy::from_name(&o.strategy).is_ok_and(|s| s.is_suppressible())
            }
            _ => true,
        }
    }

    /// Sets the suppressed flag.
    ///
    /// # Errors
    /// Code 3 for an object that cannot be suppressed or an empty additive container.
    pub fn set_suppressed(&mut self, id: ObjectId, v: bool) -> CamResult<()> {
        self.check_flag_target(id)?;
        if !self.is_suppressible(id) {
            return Err(bad("this object cannot be suppressed"));
        }
        self.object_mut(id)?.is_suppressed = v;
        self.invalidate_affected_builds(id);
        Ok(())
    }

    /// Sets the optional flag.
    ///
    /// # Errors
    /// Code 3 for an empty additive container.
    pub fn set_optional(&mut self, id: ObjectId, v: bool) -> CamResult<()> {
        self.check_flag_target(id)?;
        self.object_mut(id)?.is_optional = v;
        Ok(())
    }

    /// Sets the light bulb of this node.
    ///
    /// # Errors
    /// Code 3 for an empty additive container.
    pub fn set_light_bulb(&mut self, id: ObjectId, v: bool) -> CamResult<()> {
        self.check_flag_target(id)?;
        self.object_mut(id)?.is_light_bulb_on = v;
        Ok(())
    }

    /// Renames an object; a name another object uses is made unique as
    /// [`CamDocument::unique_rename`] describes.
    ///
    /// # Errors
    /// Code 3 for an unknown id.
    pub fn set_name(&mut self, id: ObjectId, name: &str) -> CamResult<()> {
        self.object(id)?;
        let unique = self.unique_rename(id, name);
        self.object_mut(id)?.name = unique;
        Ok(())
    }

    /// Sets the notes.
    ///
    /// # Errors
    /// Code 3 for an unknown id.
    pub fn set_notes(&mut self, id: ObjectId, notes: &str, color: NoteIconColors) -> CamResult<()> {
        let o = self.object_mut(id)?;
        o.notes = notes.to_string();
        o.note_icon_color = color;
        Ok(())
    }

    // ---------------------------------------------------------------- tree edits

    /// Deletes an object and everything below it; NC programs drop references to it.
    ///
    /// # Errors
    /// Code 3 for a body-preset or process-simulation container.
    pub fn delete(&mut self, id: ObjectId) -> CamResult<bool> {
        let o = self.object(id)?;
        if matches!(
            o.kind,
            ObjectKind::AdditiveContainer(
                CAMAdditiveContainerTypes::BodyPresetCAMAdditiveContainerType
                    | CAMAdditiveContainerTypes::AdditiveProcessSimulationCAMAdditiveContainerType
            )
        ) {
            return Err(bad("this container cannot be deleted"));
        }
        if matches!(o.kind, ObjectKind::Setup(_)) {
            self.events.push(SetupEvent {
                kind: SetupEventKind::Destroying,
                setup: id,
            });
        }
        self.invalidate_affected_builds(id);
        let mut doomed = Vec::new();
        self.subtree(id, &mut doomed);
        if let Some(p) = self.objects[&id].parent {
            self.objects
                .get_mut(&p)
                .expect("parent")
                .children
                .retain(|c| *c != id);
        }
        self.roots.retain(|r| *r != id);
        self.nc_programs.retain(|r| *r != id);
        for d in &doomed {
            self.objects.remove(d);
            if self.active_setup == Some(*d) {
                self.active_setup = None;
            }
        }
        for o in self.objects.values_mut() {
            o.nc_operations.retain(|x| !doomed.contains(x));
        }
        Ok(true)
    }

    fn subtree(&self, id: ObjectId, out: &mut Vec<ObjectId>) {
        out.push(id);
        if let Some(o) = self.objects.get(&id) {
            for &c in &o.children {
                self.subtree(c, out);
            }
        }
    }

    /// Where an object would go relative to `anchor` (before/after) or into a container.
    fn placement(
        &self,
        id: ObjectId,
        anchor: ObjectId,
        how: Place,
    ) -> CamResult<(Option<ObjectId>, usize)> {
        let moving = self.object(id)?.kind;
        let (parent, index) = match how {
            Place::Into => {
                let c = self.object(anchor)?;
                (Some(anchor), c.children.len())
            }
            Place::Before | Place::After => {
                let a = self.object(anchor)?;
                let siblings: &[ObjectId] = match a.parent {
                    Some(p) => &self.objects[&p].children,
                    None => &self.roots,
                };
                let i = siblings
                    .iter()
                    .position(|s| *s == anchor)
                    .unwrap_or(siblings.len());
                (a.parent, if how == Place::After { i + 1 } else { i })
            }
        };
        match (moving, parent) {
            (ObjectKind::Setup(_), None) => {}
            (ObjectKind::Setup(_), Some(p))
                if matches!(self.objects[&p].kind, ObjectKind::SetupGroup(_)) => {}
            (ObjectKind::Setup(_) | ObjectKind::SetupGroup(_), _) => {
                return Err(bad("a setup cannot be placed inside another object"));
            }
            (_, None) => return Err(bad("only setups can be placed at the top level")),
            (_, Some(p)) => {
                let pk = self.objects[&p].kind;
                if !matches!(
                    pk,
                    ObjectKind::Setup(_) | ObjectKind::Folder | ObjectKind::Pattern
                ) {
                    return Err(bad("the target is not a setup, folder or pattern"));
                }
                // No moving a container into itself.
                let mut sub = Vec::new();
                self.subtree(id, &mut sub);
                if sub.contains(&p) {
                    return Err(bad("an object cannot be placed inside itself"));
                }
                let target_type = self.setup_type_of(p);
                let ready = self.additive_ready(p);
                let mut ops = Vec::new();
                self.collect_ops(id, &mut ops);
                for op in ops {
                    let s = Strategy::from_name(&self.objects[&op].strategy)?;
                    if target_type.is_some_and(|t| !s.is_allowed_in(t, ready)) {
                        return Err(bad("the target setup does not allow this strategy"));
                    }
                }
            }
        }
        Ok((parent, index))
    }

    fn detach(&mut self, id: ObjectId) -> (Option<ObjectId>, usize) {
        let parent = self.objects[&id].parent;
        let list = match parent {
            Some(p) => &mut self.objects.get_mut(&p).expect("parent").children,
            None => &mut self.roots,
        };
        let i = list.iter().position(|c| *c == id).unwrap_or(0);
        list.remove(i);
        (parent, i)
    }

    fn insert_at(&mut self, id: ObjectId, parent: Option<ObjectId>, index: usize) {
        self.objects.get_mut(&id).expect("object").parent = parent;
        let list = match parent {
            Some(p) => &mut self.objects.get_mut(&p).expect("parent").children,
            None => &mut self.roots,
        };
        list.insert(index.min(list.len()), id);
    }

    fn move_to(&mut self, id: ObjectId, anchor: ObjectId, how: Place) -> CamResult<bool> {
        if id == anchor {
            return Err(bad("an object cannot be moved relative to itself"));
        }
        let (parent, mut index) = self.placement(id, anchor, how)?;
        let old_setup = self.parent_setup(id)?;
        self.invalidate_affected_builds(id);
        let (old_parent, old_index) = self.detach(id);
        if old_parent == parent && old_index < index {
            index -= 1;
        }
        self.insert_at(id, parent, index);
        self.invalidate_affected_builds(id);
        if self.parent_setup(id)? != old_setup {
            let mut ops = Vec::new();
            self.collect_ops(id, &mut ops);
            for op in ops {
                self.objects.get_mut(&op).expect("op").valid = false;
            }
        }
        Ok(true)
    }

    /// Moves before another object (`moveBefore`).
    ///
    /// # Errors
    /// Code 3 for a disallowed move.
    pub fn move_before(&mut self, id: ObjectId, anchor: ObjectId) -> CamResult<bool> {
        self.move_to(id, anchor, Place::Before)
    }

    /// Moves after another object (`moveAfter`).
    ///
    /// # Errors
    /// Code 3 for a disallowed move.
    pub fn move_after(&mut self, id: ObjectId, anchor: ObjectId) -> CamResult<bool> {
        self.move_to(id, anchor, Place::After)
    }

    /// Moves to the end of a container (`moveInto`).
    ///
    /// # Errors
    /// Code 3 for a disallowed move.
    pub fn move_into(&mut self, id: ObjectId, container: ObjectId) -> CamResult<bool> {
        self.move_to(id, container, Place::Into)
    }

    fn clone_subtree(&mut self, id: ObjectId, map: &mut BTreeMap<ObjectId, ObjectId>) -> ObjectId {
        let src = self.objects[&id].clone();
        let new_id = self.alloc();
        map.insert(id, new_id);
        let mut copy = src.clone();
        copy.id = new_id;
        copy.name = self.copy_name(&src.name);
        copy.children = Vec::new();
        self.objects.insert(new_id, copy);
        for c in src.children {
            let nc = self.clone_subtree(c, map);
            self.objects.get_mut(&nc).expect("copy").parent = Some(new_id);
            self.objects
                .get_mut(&new_id)
                .expect("copy")
                .children
                .push(nc);
        }
        new_id
    }

    fn copy_to(&mut self, id: ObjectId, anchor: ObjectId, how: Place) -> CamResult<ObjectId> {
        if matches!(self.object(id)?.kind, ObjectKind::AdditiveContainer(_)) {
            return Err(bad("additive containers cannot be copied"));
        }
        let (parent, index) = self.placement(id, anchor, how)?;
        let mut map = BTreeMap::new();
        let new_id = self.clone_subtree(id, &mut map);
        // References inside the copied subtree point at the copies.
        for &n in map.values() {
            let o = self.objects.get_mut(&n).expect("copy");
            for r in &mut o.nc_operations {
                if let Some(m) = map.get(r) {
                    *r = *m;
                }
            }
        }
        self.insert_at(new_id, parent, index);
        self.invalidate_affected_builds(new_id);
        if self.parent_setup(new_id).ok() != self.parent_setup(id).ok() {
            for op in self.expand(&[new_id]) {
                let o = self.objects.get_mut(&op).expect("copied operation");
                if o.build.is_some()
                    || o.orientation.is_some()
                    || SupportKind::strategy(&o.strategy).is_some()
                {
                    o.valid = false;
                }
            }
        }
        if matches!(self.objects[&new_id].kind, ObjectKind::Setup(_)) {
            self.events.push(SetupEvent {
                kind: SetupEventKind::Created,
                setup: new_id,
            });
        }
        Ok(new_id)
    }

    /// Copies before another object (`copyBefore`); returns the copy.
    ///
    /// # Errors
    /// Code 3 for a disallowed copy.
    pub fn copy_before(&mut self, id: ObjectId, anchor: ObjectId) -> CamResult<ObjectId> {
        self.copy_to(id, anchor, Place::Before)
    }

    /// Copies after another object (`copyAfter`).
    ///
    /// # Errors
    /// Code 3 for a disallowed copy.
    pub fn copy_after(&mut self, id: ObjectId, anchor: ObjectId) -> CamResult<ObjectId> {
        self.copy_to(id, anchor, Place::After)
    }

    /// Copies to the end of a container (`copyInto`).
    ///
    /// # Errors
    /// Code 3 for a disallowed copy.
    pub fn copy_into(&mut self, id: ObjectId, container: ObjectId) -> CamResult<ObjectId> {
        self.copy_to(id, container, Place::Into)
    }

    /// Duplicates right after itself (`duplicate`).
    ///
    /// # Errors
    /// Code 3 for an object that cannot be duplicated.
    pub fn duplicate(&mut self, id: ObjectId) -> CamResult<ObjectId> {
        self.copy_to(id, id, Place::After)
    }

    // ---------------------------------------------------------------- NC programs

    /// A new NC program input.
    #[must_use]
    pub fn create_nc_program_input(&self) -> NcProgramInput {
        NcProgramInput {
            parameters: CamParameters::new(
                "ncprogram",
                nc_program_parameter_defs(),
                Some(&self.user_defaults),
            ),
            operations: Vec::new(),
            display_name: String::new(),
        }
    }

    /// Creates an NC program (`NCPrograms.add`). Duplicate names are allowed. When every
    /// operation belongs to one setup, its program name and comment become the NC program's.
    ///
    /// # Errors
    /// Code 3 for an unknown operation id.
    pub fn add_nc_program(&mut self, mut input: NcProgramInput) -> CamResult<ObjectId> {
        self.check_nc_selection(&input.operations)?;
        let setups: Vec<Option<ObjectId>> = input
            .operations
            .iter()
            .map(|o| self.parent_setup(*o).ok().flatten())
            .collect();
        if let Some(Some(s)) = setups.first()
            && setups.iter().all(|x| *x == Some(*s))
        {
            let sp = &self.objects[s].parameters;
            let ctx = EditContext::default();
            for (from, to) in [
                ("job_programName", "nc_program_name"),
                ("job_programComment", "nc_program_comment"),
            ] {
                if let Some(p) = sp.item_by_name(from) {
                    let e = p.expression().to_string();
                    let _ = input.parameters.set_expression(to, &e, ctx);
                }
            }
        }
        let name = if input.display_name.is_empty() {
            self.next_default_name("ncprogram", "NCProgram")
        } else {
            input.display_name.clone()
        };
        let id = self.blank(ObjectKind::NcProgram, name, "ncprogram", input.parameters);
        self.objects.get_mut(&id).expect("new").nc_operations = input.operations;
        self.nc_programs.push(id);
        Ok(id)
    }

    fn check_nc_selection(&self, ids: &[ObjectId]) -> CamResult<()> {
        for &id in ids {
            if self.object(id)?.kind == ObjectKind::NcProgram {
                return Err(bad("an NC program cannot contain another program"));
            }
        }
        Ok(())
    }

    /// Replace the ordered source selection without changing the program parameters.
    ///
    /// # Errors
    /// Unknown selections, nested programs or a protected program.
    pub fn set_nc_program_operations(&mut self, id: ObjectId, ids: Vec<ObjectId>) -> CamResult<()> {
        if self.object(id)?.kind != ObjectKind::NcProgram || self.is_effectively_protected(id) {
            return Err(bad("expected an editable NC program"));
        }
        self.check_nc_selection(&ids)?;
        self.object_mut(id)?.nc_operations = ids;
        Ok(())
    }

    /// The first NC program with that name in order.
    #[must_use]
    pub fn nc_program_by_name(&self, name: &str) -> Option<ObjectId> {
        self.nc_programs
            .iter()
            .copied()
            .find(|n| self.objects[n].name == name)
    }

    /// The operations an NC program posts: its operations and containers expanded, minus
    /// suppressed ones and ones without a valid toolpath, in setup order or ordered by tool
    /// (stable within equal tools, in first-use order) when `nc_program_orderByTool` is on.
    ///
    /// # Errors
    /// Code 3 when `id` is not an NC program.
    pub fn nc_program_filtered_operations(&self, id: ObjectId) -> CamResult<Vec<ObjectId>> {
        let o = self.object(id)?;
        if o.kind != ObjectKind::NcProgram {
            return Err(bad("the object is not an NC program"));
        }
        let mut ops = self.expand(&o.nc_operations);
        ops.retain(|op| {
            !self.is_effectively_suppressed(*op)
                && self.operation_state(*op).ok() == Some(OperationStates::IsValidOperationState)
        });
        if o.parameters.boolean("nc_program_orderByTool", &[]) == Some(true) {
            let mut order: Vec<Option<String>> = Vec::new();
            for op in &ops {
                let g = self.objects[op].tool.as_ref().map(|t| t.guid.clone());
                if !order.contains(&g) {
                    order.push(g);
                }
            }
            let key = |op: &ObjectId| {
                let g = self.objects[op].tool.as_ref().map(|t| t.guid.clone());
                order.iter().position(|x| *x == g).unwrap_or(0)
            };
            ops.sort_by_key(key);
        }
        Ok(ops)
    }

    // ---------------------------------------------------------------- generation

    /// Expands objects to operations in tree order (containers recursively), without
    /// duplicates.
    #[must_use]
    pub fn expand(&self, ids: &[ObjectId]) -> Vec<ObjectId> {
        let mut out = Vec::new();
        for &i in ids {
            let mut ops = Vec::new();
            if let Some(program) = self
                .objects
                .get(&i)
                .filter(|o| o.kind == ObjectKind::NcProgram)
            {
                for &root in &program.nc_operations {
                    self.collect_ops(root, &mut ops);
                }
            } else {
                self.collect_ops(i, &mut ops);
            }
            for o in ops {
                if !out.contains(&o) {
                    out.push(o);
                }
            }
        }
        out
    }

    /// The operation state.
    ///
    /// # Errors
    /// Code 3 when `id` is not an operation.
    pub fn operation_state(&self, id: ObjectId) -> CamResult<OperationStates> {
        self.require_operation(id)?;
        let o = &self.objects[&id];
        let produces = Strategy::from_name(&o.strategy).is_ok_and(|s| s.is_toolpath_strategy());
        Ok(if self.is_effectively_suppressed(id) {
            OperationStates::SuppressedOperationState
        } else if produces && o.toolpath.is_none() {
            OperationStates::NoToolpathOperationState
        } else if o.valid || !produces {
            OperationStates::IsValidOperationState
        } else {
            OperationStates::IsInvalidOperationState
        })
    }

    /// The generated toolpath of an operation.
    #[must_use]
    pub fn toolpath(&self, id: ObjectId) -> Option<&Toolpath> {
        self.objects.get(&id).and_then(|o| o.toolpath.as_ref())
    }

    /// Toolpath present and not invalidated (`isToolpathValid`).
    #[must_use]
    pub fn is_toolpath_valid(&self, id: ObjectId) -> bool {
        self.objects
            .get(&id)
            .is_some_and(|o| o.toolpath.is_some() && o.valid)
    }

    /// `CAM.generateToolpath`: an empty argument is refused, so is a single protected object
    /// or a non-container protected object in a list; containers pass and the kernel skips
    /// their protected children.
    ///
    /// # Errors
    /// Code 3 as described.
    pub fn generate_toolpath(
        &mut self,
        ids: &[ObjectId],
        model: &dyn DesignModel,
    ) -> CamResult<GenerateToolpathFuture> {
        if ids.is_empty() {
            return Err(bad("there are no CAM objects to generate"));
        }
        for &i in ids {
            let o = self.object(i)?;
            let protected = o.is_protected || self.is_effectively_protected(i);
            if protected && (ids.len() == 1 || !o.kind.is_container()) {
                return Err(bad("a protected operation cannot be regenerated"));
            }
        }
        let ops = self.expand(ids);
        let done = self.run_generation(&ops, false, model);
        Ok(GenerateToolpathFuture {
            number_of_completed: done,
            number_of_tasks: ops.len(),
            number_of_completed_tasks: done,
            operations: ops,
        })
    }

    /// `CAM.generateAllToolpaths`; `skip_valid` regenerates only operations that are not
    /// valid.
    pub fn generate_all_toolpaths(
        &mut self,
        skip_valid: bool,
        model: &dyn DesignModel,
    ) -> GenerateToolpathFuture {
        let ops = self.all_operations(None);
        let done = self.run_generation(&ops, skip_valid, model);
        GenerateToolpathFuture {
            number_of_completed: done,
            number_of_tasks: ops.len(),
            number_of_completed_tasks: done,
            operations: ops,
        }
    }

    fn run_generation(
        &mut self,
        ops: &[ObjectId],
        skip_valid: bool,
        model: &dyn DesignModel,
    ) -> usize {
        self.check_validity(model);
        self.generate_ids(ops, skip_valid, model);
        ops.len()
    }

    /// The kernel generation pass over ids: unknown ids are skipped; each found object is
    /// stamped with the current counter and generated; the counter is incremented after the
    /// pass. Returns true when any object reported success.
    pub fn generate_ids(
        &mut self,
        ids: &[ObjectId],
        skip_valid: bool,
        model: &dyn DesignModel,
    ) -> bool {
        let mut any = false;
        for &id in ids {
            if !self.objects.contains_key(&id) {
                continue;
            }
            let stamp = self.generation_counter;
            self.objects.get_mut(&id).expect("found").generation_stamp = stamp;
            any |= self.generate_one(id, skip_valid, model);
        }
        self.generation_counter += 1;
        any
    }

    fn generate_one(&mut self, id: ObjectId, skip_valid: bool, model: &dyn DesignModel) -> bool {
        let o = &self.objects[&id];
        if o.kind != ObjectKind::Operation {
            return true;
        }
        let Ok(strategy) = Strategy::from_name(&o.strategy) else {
            return true;
        };
        if !strategy.is_toolpath_strategy() {
            return true;
        }
        if self.is_effectively_suppressed(id) && !strategy.is_support() {
            return true;
        }
        if self.is_effectively_protected(id) {
            return true;
        }
        if skip_valid && self.is_toolpath_valid(id) {
            return true;
        }
        let mut supports = Vec::new();
        let mut build = None;
        let mut orientation = None;
        let mut face_path = None;
        let result = if let Some(source) = &o.imported_cld {
            source.to_toolpath().map_err(|e| e.message)
        } else if matches!(
            strategy.name,
            "parallel"
                | "spiral"
                | "radial"
                | "contour3d"
                | "pocket_clearing"
                | "adaptive"
                | "turning_profile"
                | "turning_profile_finishing"
                | "turning_profile_roughing"
        ) {
            self.generation_input(id, strategy, model).and_then(|i| {
                let setup = self
                    .parent_setup(id)
                    .map_err(|e| e.message)?
                    .ok_or("missing setup")?;
                let op = &self.objects[&id];
                let ball = op
                    .tool
                    .as_ref()
                    .is_some_and(|tool| tool.tool_type == crate::tool::ToolType::BallEndMill);
                let tolerance = op.parameters.float("tolerance", &[]).unwrap_or(0.001);
                let mut meshes = Vec::new();
                for entity in &self.objects[&setup].models {
                    let mut bodies = model.bodies_of(entity);
                    if bodies.is_empty() {
                        bodies.push(entity.clone());
                    }
                    for body in bodies {
                        let (mesh, _) = model
                            .print_mesh(&body)
                            .ok_or("missing machining geometry")?;
                        if mesh.faces.is_empty() {
                            return Err("missing machining geometry".into());
                        }
                        meshes.push(mesh);
                    }
                }
                if strategy.is_turning() {
                    crate::toolpath::generate::turning::generate(&i, &meshes, tolerance)
                } else if matches!(strategy.name, "parallel" | "radial" | "spiral") {
                    crate::toolpath::generate::surface::parallel(&i, &meshes, ball, tolerance)
                } else {
                    crate::toolpath::generate::waterline::generate(&i, &meshes, tolerance)
                }
                .map_err(|e| e.to_string())
            })
        } else if strategy.name == "face" {
            self.generation_input(id, strategy, model).and_then(|i| {
                let op = crate::toolpath::generate::linked_face(&i, &self.objects[&id].parameters)
                    .map_err(|e| e.to_string())?;
                let mut tp = op.to_toolpath().map_err(|e| e.message)?;
                tp.spindle_speed = i.spindle_speed;
                face_path = Some(op);
                Ok(tp)
            })
        } else if strategy.name == "automatic_orientation" {
            self.calculate_orientation(id, model).map(|result| {
                orientation = Some(result);
                Toolpath::default()
            })
        } else if let Some(kind) = SupportKind::strategy(strategy.name) {
            self.calculate_supports(id, model, kind)
                .map(|data| {
                    supports = data;
                    Toolpath::default()
                })
                .map_err(|e| e.message)
        } else if strategy.name == "additive_buildstyle" {
            let parts = self
                .parent_setup(id)
                .ok()
                .flatten()
                .map_or(&[][..], |s| self.objects[&s].models.as_slice());
            o.build_settings
                .ok_or_else(|| "missing build settings".to_owned())
                .and_then(|settings| {
                    let mut data =
                        Build::generate(parts, model, settings).map_err(|e| e.message)?;
                    let setup = self.parent_setup(id).map_err(|e| e.message)?;
                    let selected = self
                        .active_supports(setup, Some(id), model)
                        .map_err(|e| e.message)?;
                    for (part, mesh) in selected {
                        data.add_mesh(part, &mesh, settings)
                            .map_err(|e| e.message)?;
                    }
                    Ok(data)
                })
                .map(|data| {
                    build = Some(data);
                    Toolpath::default()
                })
        } else if strategy.family == Family::Additive {
            Ok(Toolpath::default())
        } else {
            self.generation_input(id, strategy, model).and_then(|i| {
                if strategy.family == Family::Clearing2D {
                    let parameters = &self.objects[&id].parameters;
                    if let Some(GeometryValue::Contours(selections)) = parameters
                        .item_by_name("contours")
                        .and_then(|p| p.geometry())
                    {
                        let mut automatic = false;
                        let mut explicit = false;
                        for s in selections.items() {
                            if matches!(
                                s.kind(),
                                crate::selection::CurveSelectionKind::PocketRecognition(_)
                            ) {
                                automatic = true;
                            } else {
                                explicit = true;
                            }
                        }
                        if automatic {
                            if explicit {
                                return Err(
                                    "cannot combine automatic floors with fixed-depth boundaries"
                                        .into(),
                                );
                            }
                            let dz = i.bottom_height - i.model.ok_or("missing setup bounds")?.min.z;
                            return crate::toolpath::generate::recognized_pockets(i, dz)
                                .map_err(|e| e.to_string());
                        }
                    }
                }
                generate(&i).map_err(|e| e.to_string())
            })
        };
        let revision = model.revision();
        let o = self.objects.get_mut(&id).expect("found");
        o.supports = supports;
        o.build = build;
        o.orientation = orientation;
        o.face_path = face_path;
        match result {
            Ok(tp) => {
                o.toolpath = Some(tp);
                o.valid = true;
                o.generated_revision = Some(revision);
                o.error.clear();
                true
            }
            Err(e) => {
                o.toolpath = None;
                o.valid = false;
                o.error = e;
                false
            }
        }
    }

    pub(crate) fn current_build(&self, id: ObjectId, model: &dyn DesignModel) -> Option<&Build> {
        let build = self.additive_build(id)?;
        (self.objects[&id].generated_revision == Some(model.revision())
            && !self.is_effectively_suppressed(id))
        .then_some(build)
    }

    pub(crate) fn active_supports(
        &self,
        setup: Option<ObjectId>,
        before: Option<ObjectId>,
        model: &dyn DesignModel,
    ) -> CamResult<Vec<(EntityRef, Mesh)>> {
        let mut selected = Vec::new();
        for op in self
            .all_operations(setup)
            .into_iter()
            .take_while(|&op| Some(op) != before)
        {
            if self.is_effectively_suppressed(op) {
                continue;
            }
            let source = &self.objects[&op];
            if source.strategy == "delete_supports" {
                selected.clear()
            }
            if let Some(kind) = SupportKind::strategy(&source.strategy) {
                if self.is_toolpath_valid(op) && source.generated_revision == Some(model.revision())
                {
                    selected.extend(source.supports.clone())
                } else {
                    selected.extend(self.calculate_supports(op, model, kind)?)
                }
            }
        }
        Ok(selected)
    }

    fn calculate_supports(
        &self,
        id: ObjectId,
        model: &dyn DesignModel,
        kind: SupportKind,
    ) -> CamResult<Vec<(EntityRef, Mesh)>> {
        let setup = self
            .parent_setup(id)?
            .ok_or_else(|| bad("support has no setup"))?;
        let settings = self.objects[&id]
            .support_settings
            .unwrap_or_else(|| BarSupportSettings {
                platform_z: self
                    .machine(setup)
                    .and_then(|m| m.platform)
                    .map_or(0., |(origin, _)| origin[2] * 0.1),
                ..Default::default()
            });
        let mut supports = Vec::new();
        for part in &self.objects[&setup].models {
            let (mesh, _) = model
                .print_mesh(part)
                .ok_or_else(|| bad("missing support mesh"))?;
            let geometry = support_mesh::generate(&mesh, kind, &settings)
                .ok_or_else(|| bad("invalid support geometry"))?;
            if !geometry.faces.is_empty() {
                supports.push((part.clone(), geometry))
            }
        }
        Ok(supports)
    }

    fn invalidate_affected_builds(&mut self, id: ObjectId) {
        if self.expand(&[id]).iter().any(|op| {
            let name = &self.objects[op].strategy;
            SupportKind::strategy(name).is_some() || name == "delete_supports"
        }) {
            self.invalidate_support_builds(id)
        }
    }

    fn invalidate_support_builds(&mut self, id: ObjectId) {
        if let Ok(Some(setup)) = self.parent_setup(id) {
            for op in self.all_operations(Some(setup)) {
                if let Some(o) = self.objects.get_mut(&op)
                    && o.build.is_some()
                {
                    o.valid = false
                }
            }
        }
    }

    /// Configure anchor spacing, widths, overhang angle and platform height.
    pub fn set_support_settings(
        &mut self,
        id: ObjectId,
        settings: BarSupportSettings,
    ) -> CamResult<()> {
        let o = self.object_mut(id)?;
        if SupportKind::strategy(&o.strategy).is_none() {
            return Err(bad("expected a support operation"));
        }
        o.support_settings = Some(settings);
        o.valid = false;
        self.invalidate_support_builds(id);
        Ok(())
    }

    /// Generated support meshes paired with their parent models.
    pub fn support_meshes(&self, id: ObjectId) -> Option<&[(EntityRef, Mesh)]> {
        let o = self.objects.get(&id)?;
        if !o.valid
            || self.is_effectively_suppressed(id)
            || SupportKind::strategy(&o.strategy).is_none()
        {
            return None;
        }
        Some(&o.supports)
    }

    /// Saved layer generation settings, including after reopening a setup.
    #[must_use]
    pub fn build_settings(&self, id: ObjectId) -> Option<BuildSettings> {
        self.objects.get(&id)?.build_settings
    }

    /// Set the slicing and exposure settings for an additive build.
    pub fn set_build_settings(&mut self, id: ObjectId, settings: BuildSettings) -> CamResult<()> {
        let o = self.object_mut(id)?;
        if o.strategy != "additive_buildstyle" {
            return Err(bad("expected additive build operation"));
        }
        o.build_settings = Some(settings);
        o.valid = false;
        Ok(())
    }

    /// The last successful build while its source geometry and settings are valid.
    pub fn additive_build(&self, id: ObjectId) -> Option<&Build> {
        let o = self.objects.get(&id)?;
        if !o.valid {
            return None;
        }
        o.build.as_ref()
    }

    /// Select an occurrence or body for automatic orientation in a multi-part setup.
    pub fn set_orientation_target(
        &mut self,
        id: ObjectId,
        target: EntityRef,
        settings: OrientationSettings,
    ) -> CamResult<()> {
        let o = self.object_mut(id)?;
        if o.strategy != "automatic_orientation" {
            return Err(bad("expected automatic orientation"));
        }
        o.models = vec![target];
        o.orientation_settings = settings;
        o.valid = false;
        Ok(())
    }

    fn calculate_orientation(
        &self,
        id: ObjectId,
        model: &dyn DesignModel,
    ) -> Result<(EntityRef, OptimizedOrientationResults), String> {
        let setup = self
            .parent_setup(id)
            .ok()
            .flatten()
            .ok_or("orientation has no setup")?;
        let o = &self.objects[&id];
        let targets = if o.models.is_empty() {
            &self.objects[&setup].models
        } else {
            &o.models
        };
        let [target] = targets.as_slice() else {
            return Err("select one model to orient".into());
        };
        let (mesh, initial) = model.print_mesh(target).ok_or("missing print geometry")?;
        let mut platform = Platform::generic_fff();
        if let Some((origin, size)) = self.machine(setup).and_then(|m| m.platform) {
            platform.origin = origin.map(|x| x * 0.1);
            platform.size = size.map(|x| x * 0.1);
        }
        let results = orientation::optimize(&mesh, initial, &platform, o.orientation_settings)
            .ok_or("no printable orientation fits the platform")?;
        Ok((target.clone(), results))
    }

    /// Generated orientations, available until the operation becomes invalid.
    pub fn orientation_results(&self, id: ObjectId) -> Option<&OptimizedOrientationResults> {
        let o = self.objects.get(&id)?;
        if !o.valid {
            return None;
        }
        Some(&o.orientation.as_ref()?.1)
    }

    /// Set the active solution and invalidate operations affected by the design edit.
    pub fn select_orientation(
        &mut self,
        id: ObjectId,
        index: usize,
        model: &mut dyn DesignModel,
    ) -> CamResult<()> {
        self.check_validity(model);
        if !self.is_toolpath_valid(id)
            || self.is_effectively_protected(id)
            || self.is_effectively_suppressed(id)
        {
            return Err(bad("orientation is not editable"));
        }
        let o = self.object_mut(id)?;
        let (target, results) = o
            .orientation
            .as_mut()
            .ok_or_else(|| bad("missing orientation results"))?;
        if !results.select(index, |pose| model.place_print_mesh(target, pose)) {
            return Err(bad("could not apply orientation"));
        }
        o.generated_revision = Some(model.revision());
        self.check_validity(model);
        Ok(())
    }

    /// Uncut stock in the same setup frame and units as generation. Use
    /// the selected stock geometry for a solid setup, including its voids.
    ///
    /// # Errors
    /// Missing or unresolvable stock, invalid resolution or a degenerate box.
    pub fn simulation_stock(
        &self,
        setup: ObjectId,
        model: &dyn DesignModel,
        resolution: u16,
    ) -> CamResult<crate::stock::DexelStock> {
        use crate::stock::DexelStock;
        if !(1..=512).contains(&resolution) {
            return Err(bad("stock resolution outside 1 to 512"));
        }
        let s = self.object(setup)?;
        if s.kind != ObjectKind::Setup(OperationTypes::MillingOperation) {
            return Err(bad("select a milling setup"));
        }
        let (_, bounds) = Self::machining_bounds(s, model).map_err(bad)?;
        let min = bounds.min.as_array();
        let max = bounds.max.as_array();
        let span = std::array::from_fn::<_, 3, _>(|axis| max[axis] - min[axis]);
        if span.iter().any(|&n| !n.is_finite() || n <= 0.) {
            return Err(bad("invalid stock dimensions"));
        }
        let cell = span[0].max(span[1]) / f64::from(resolution);
        if cell <= 0. {
            return Err(bad("invalid stock precision"));
        }
        if s.stock_mode != SetupStockModes::SolidStock {
            return Ok(DexelStock::from_box(min, max, cell));
        }
        let mut stock = DexelStock::empty([min[0], min[1]], [max[0], max[1]], cell);
        for entity in &s.stock_solids {
            let mut triangles = Vec::new();
            let (mesh, _) = model
                .print_mesh(entity)
                .ok_or_else(|| bad("missing stock surface"))?;
            if mesh.faces.is_empty() {
                return Err(bad("stock solid has no surface"));
            }
            for face in &mesh.faces {
                let mut tri = [[0.; 3]; 3];
                for (out, index) in tri.iter_mut().zip(face) {
                    *out = mesh
                        .nodes
                        .get(*index)
                        .ok_or_else(|| bad("missing stock vertex"))?
                        .as_array();
                    if !out.iter().all(|x| x.is_finite()) {
                        return Err(bad("invalid stock point"));
                    }
                }
                triangles.push(tri);
            }
            stock.add_solid(&triangles);
        }
        Ok(stock)
    }

    fn machining_bounds(
        s: &CamObject,
        model: &dyn DesignModel,
    ) -> Result<(BoundingBox3, BoundingBox3), String> {
        let mut model_box: Option<BoundingBox3> = None;
        for m in &s.models {
            if let Some(b) = model.bounding_box(m) {
                match &mut model_box {
                    Some(acc) => acc.combine(&b),
                    None => model_box = Some(b),
                }
            }
        }
        let mbox = model_box.ok_or_else(|| "the setup has no model".to_string())?;
        let sp = &s.parameters;
        let len = |p: &CamParameters, n: &str| p.float(n, &[]).unwrap_or(0.0);
        let (side, top, bottom) = (
            len(sp, "job_stockOffsetSides"),
            len(sp, "job_stockOffsetTop"),
            len(sp, "job_stockOffsetBottom"),
        );
        let stock = if s.stock_mode == SetupStockModes::SolidStock {
            s.stock_solids
                .iter()
                .filter_map(|m| model.bounding_box(m))
                .reduce(|mut a, b| {
                    a.combine(&b);
                    a
                })
                .ok_or_else(|| "missing stock solid".to_string())?
        } else {
            BoundingBox3::new(
                Point3::new(mbox.min.x - side, mbox.min.y - side, mbox.min.z - bottom),
                Point3::new(mbox.max.x + side, mbox.max.y + side, mbox.max.z + top),
            )
        };
        Ok((mbox, stock))
    }

    fn generation_input(
        &mut self,
        id: ObjectId,
        strategy: Strategy,
        model: &dyn DesignModel,
    ) -> Result<GenerationInput, String> {
        let setup = self
            .parent_setup(id)
            .ok()
            .flatten()
            .ok_or_else(|| "the operation is not in a setup".to_string())?;
        let s = &self.objects[&setup];
        let (mbox, stock) = Self::machining_bounds(s, model)?;
        let sp = &s.parameters;
        let setup_table = sp.table().clone();
        let setup_models = s.models.clone();
        let parents = [&setup_table];
        let o = self.objects.get_mut(&id).expect("op");
        let contours = match o.parameters.geometry_mut("contours") {
            Ok(GeometryValue::Contours(c)) => {
                let resolved = c.resolve_in_setup(model, &setup_models);
                if let Some(missing) = c.items().iter().find(|s| s.diagnostics.has_error()) {
                    return Err(missing.diagnostics.error.clone());
                }
                resolved
            }
            _ => Vec::new(),
        };
        let p = &o.parameters;
        let f = |n: &str| p.float(n, &parents).unwrap_or(0.0);
        let tool_diameter = match &o.tool {
            Some(t) => t.geometry.cutter_diameter,
            None => f("tool_diameter"),
        };
        let face = strategy.name == "face";
        let retract_height = stock.max.z + f("retractHeight_offset");
        let bottom_height = (if face { mbox.max.z } else { mbox.min.z }) + f("bottomHeight_offset");
        let top_height = stock.max.z + f("topHeight_offset");
        Ok(GenerationInput {
            strategy,
            tool_diameter,
            stepover: f("stepover"),
            stepdown: if strategy.name == "thread" {
                f("threadPitch")
            } else if face && !p.boolean("useMultipleDepths", &parents).unwrap_or(false) {
                (top_height - bottom_height).max(1e-9)
            } else {
                f("maximumStepdown")
            },
            clearance_height: (if face { retract_height } else { stock.max.z })
                + f("clearanceHeight_offset"),
            retract_height,
            top_height,
            bottom_height,
            stock_to_leave: f("stockToLeave"),
            cutting_feed: f("tool_feedCutting"),
            plunge_feed: f("tool_feedPlunge"),
            spindle_speed: f("tool_spindleSpeed"),
            stock,
            model: Some(mbox),
            contours,
            peck: f("peckDepth"),
            tool_axis: [0.0, 0.0, 1.0],
        })
    }

    /// Scans for design changes: operations generated against another model revision become
    /// invalid (`CAM.checkValidity`).
    pub fn check_validity(&mut self, model: &dyn DesignModel) {
        let rev = model.revision();
        for o in self.objects.values_mut() {
            if o.generated_revision.is_some_and(|r| r != rev) {
                o.valid = false;
            }
        }
    }

    /// Deletes the toolpaths of the expanded objects (`CAM.clearToolpath`).
    ///
    /// # Errors
    /// Code 3 for an unknown id or an empty argument.
    pub fn clear_toolpath(&mut self, ids: &[ObjectId]) -> CamResult<bool> {
        if ids.is_empty() {
            return Err(bad("there are no CAM objects to clear"));
        }
        for &i in ids {
            self.object(i)?;
        }
        for op in self.expand(ids) {
            let o = self.objects.get_mut(&op).expect("op");
            o.toolpath = None;
            o.face_path = None;
            o.valid = false;
        }
        Ok(true)
    }

    /// True when every expanded operation is valid and up to date (`CAM.checkToolpath`).
    ///
    /// # Errors
    /// Code 3 for an unknown id or an empty argument.
    pub fn check_toolpath(&mut self, ids: &[ObjectId], model: &dyn DesignModel) -> CamResult<bool> {
        if ids.is_empty() {
            return Err(bad("there are no CAM objects to check"));
        }
        for &i in ids {
            self.object(i)?;
        }
        self.check_validity(model);
        Ok(self.expand(ids).iter().all(|op| {
            self.operation_state(*op).ok() == Some(OperationStates::IsValidOperationState)
        }))
    }

    /// `CAM.clearAllToolpaths`: clears the toolpaths of every setup's operations.
    ///
    /// # Errors
    /// Code 3 when the document has no setup.
    pub fn clear_all_toolpaths(&mut self) -> CamResult<bool> {
        let setups = self.setups();
        if setups.is_empty() {
            return Err(bad("the document has no CAM objects"));
        }
        self.clear_toolpath(&setups)
    }

    /// `CAM.checkAllToolpaths`: true when every operation of every setup is valid.
    ///
    /// # Errors
    /// Code 3 when the document has no setup.
    pub fn check_all_toolpaths(&mut self, model: &dyn DesignModel) -> CamResult<bool> {
        let setups = self.setups();
        if setups.is_empty() {
            return Err(bad("the document has no CAM objects"));
        }
        self.check_toolpath(&setups, model)
    }

    /// `CAM.getMachiningTime`. The feed scale, rapid feed and tool change time arguments do
    /// not take effect: the options are the user's preferences, overridden by the positive
    /// values of the first operation's setup machine.
    ///
    /// Pattern instances count for patterns inside a selected object; a pattern above a
    /// selected object counts once, and an NC program in the selection turns instance
    /// counting off.
    ///
    /// # Errors
    /// Code 3 when the objects resolve to no operation.
    pub fn machining_time(
        &self,
        ids: &[ObjectId],
        _feed_scale: f64,
        _rapid_feed: f64,
        _tool_change_time: f64,
    ) -> CamResult<MachiningTime> {
        let mut ops: Vec<(ObjectId, u32)> = Vec::new();
        let nc_selected = ids.iter().any(|i| {
            self.objects
                .get(i)
                .is_some_and(|o| o.kind == ObjectKind::NcProgram)
        });
        for &sel in ids {
            let o = self.object(sel)?;
            let roots: Vec<ObjectId> = if o.kind == ObjectKind::NcProgram {
                o.nc_operations.clone()
            } else {
                vec![sel]
            };
            for r in roots {
                let mut found = Vec::new();
                self.collect_ops(r, &mut found);
                for op in found {
                    if ops.iter().any(|(x, _)| *x == op) {
                        continue;
                    }
                    let instances = if nc_selected {
                        1
                    } else {
                        self.instances_below(op, r)
                    };
                    ops.push((op, instances));
                }
            }
        }
        if ops.is_empty() {
            return Err(bad("the objects contain no CAM operations"));
        }
        let mut opts = self.machining_time_preferences;
        if let Some(m) = self.parent_setup(ops[0].0)?.and_then(|s| self.machine(s)) {
            opts = m.machining_time_options(opts);
        }
        let empty = Toolpath::default();
        let timed: Vec<TimedOperation<'_>> = ops
            .iter()
            .filter(|(op, _)| !self.is_effectively_suppressed(*op))
            .map(|(op, instances)| {
                let o = &self.objects[op];
                TimedOperation {
                    tool: o.tool.as_ref().map(|t| t.number),
                    toolpath: o.toolpath.as_ref().unwrap_or(&empty),
                    instances: *instances,
                }
            })
            .collect();
        Ok(calculate(&timed, &opts))
    }

    /// Instances of `op` from the patterns between it and `root` (`root` included).
    fn instances_below(&self, op: ObjectId, root: ObjectId) -> u32 {
        let mut n = 1u32;
        let mut cur = Some(op);
        while let Some(c) = cur {
            let o = &self.objects[&c];
            if o.kind == ObjectKind::Pattern {
                n = n.saturating_mul(o.pattern_instances.max(1));
            }
            if c == root {
                break;
            }
            cur = o.parent;
        }
        n
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Place {
    Before,
    After,
    Into,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;
    use crate::model::InMemoryModel;
    use crate::tool::ToolType;

    fn machine(capability: &str) -> MachineDefinition {
        let text = crate::machine::mch::tests::SAMPLE
            .replace("[\"milling\"]", &format!("[\"{capability}\"]"));
        MachineDefinition::from_json_text(&text).unwrap()
    }

    fn doc_with_box() -> (CamDocument, InMemoryModel, ObjectId) {
        let mut model = InMemoryModel::new();
        let body = model.add_box_body(
            "body",
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(10.0, 6.0, 2.0),
        );
        let mut doc = CamDocument::new();
        let mut input = doc.create_setup_input(OperationTypes::MillingOperation);
        input.models = vec![body];
        let setup = doc.add_setup(input).unwrap();
        (doc, model, setup)
    }

    fn op(
        doc: &mut CamDocument,
        container: ObjectId,
        strategy: &str,
        model: &InMemoryModel,
    ) -> ObjectId {
        let input = doc.create_operation_input(strategy).unwrap();
        doc.add_operation(container, input, model).unwrap()
    }

    #[test]
    fn turning_uses_the_spun_section_of_every_body_and_feeds_the_shoulder() {
        let mut model = InMemoryModel::new();
        let rear = model.add_box_body(
            "rear",
            Point3::new(-1.2, -1.6, -3.),
            Point3::new(1.2, 1.6, -1.),
        );
        let nose = model.add_box_body(
            "nose",
            Point3::new(-0.6, -0.8, -1.),
            Point3::new(0.6, 0.8, 0.),
        );
        let mut doc = CamDocument::new();
        let mut input = doc.create_setup_input(OperationTypes::TurningOperation);
        input.models = vec![rear, nose];
        let setup = doc.add_setup(input).unwrap();
        doc.set_parameter_expression(setup, "job_stockOffsetSides", "9 mm")
            .unwrap();
        let ids = [
            "turning_profile",
            "turning_profile_finishing",
            "turning_profile_roughing",
        ]
        .map(|s| op(&mut doc, setup, s, &model));
        let mut doc = CamDocument::from_native(&doc.to_native().unwrap()).unwrap();
        doc.generate_toolpath(&ids, &model).unwrap();
        for id in ids {
            let path = doc
                .toolpath(id)
                .unwrap_or_else(|| panic!("{}", doc.object(id).unwrap().error));
            let mut previous = path.start;
            let mut shoulder = false;
            for m in &path.moves {
                let [x, y, z] = m.target;
                assert_eq!(y, 0.);
                if z < -1. {
                    assert!(x >= 2. - 1e-8);
                }
                if (z + 1.).abs() < 1e-8
                    && (x - 2.).abs() < 1e-8
                    && (previous[0] - 1.).abs() < 1e-8
                    && (previous[2] + 1.).abs() < 1e-8
                {
                    assert!(m.feed > 0.);
                    shoulder = true;
                }
                previous = m.target;
            }
            assert!(shoulder);
        }
    }

    #[test]
    fn placed_model_strategies_regenerate_against_the_setup_after_native_reload() {
        let (mut doc, model, setup) = doc_with_box();
        let mut ids = vec![];
        for name in [
            "contour3d",
            "pocket_clearing",
            "adaptive",
            "spiral",
            "radial",
        ] {
            ids.push(op(&mut doc, setup, name, &model));
        }
        let mut doc = CamDocument::from_native(&doc.to_native().unwrap()).unwrap();
        doc.generate_toolpath(&ids, &model).unwrap();
        for id in ids {
            let operation = doc.object(id).unwrap();
            let path = doc
                .toolpath(id)
                .unwrap_or_else(|| panic!("{}: {}", operation.strategy, operation.error));
            assert!(!path.moves.is_empty() && doc.is_toolpath_valid(id));
            if matches!(operation.strategy.as_str(), "spiral" | "radial") {
                assert!(path.moves.iter().all(|m| m.target[2] >= 2. - 1e-8));
            }
            doc.set_parameter_expression(id, "tolerance", "0.02 mm")
                .unwrap();
            assert!(!doc.is_toolpath_valid(id));
        }
    }

    #[test]
    fn parallel_faces_the_whole_top_at_the_requested_spacing() {
        let (mut doc, model, setup) = doc_with_box();
        use crate::stock::{CutOptions, DexelStock};
        let mut input = doc.create_operation_input("parallel").unwrap();
        let mut tool = Tool::new("finish", ToolType::FlatEndMill);
        tool.geometry.cutter_diameter = 1.;
        tool.geometry.flute_length = 2.;
        input.set_tool(tool);
        let id = doc.add_operation(setup, input, &model).unwrap();
        doc.set_parameter_expression(id, "stepover", "8 mm")
            .unwrap();
        doc.generate_toolpath(&[id], &model).unwrap();
        let tp = doc.toolpath(id).unwrap();
        let mut last = tp.start;
        let mut passes = 0;
        for m in &tp.moves {
            if m.movement == crate::toolpath::movement::CUTTING {
                assert!((last[2] - 2.).abs() < 1e-10 && (m.target[2] - 2.).abs() < 1e-10);
                assert_eq!(last[1], m.target[1]);
                assert_eq!((m.target[0] - last[0]).abs(), 10.);
                assert_eq!(m.target[0], if passes % 2 == 0 { 10. } else { 0. });
                passes += 1;
            }
            last = m.target;
        }
        assert_eq!(passes, 9);
        let stock = DexelStock::from_box([0.; 3], [10., 6., 2.1], 0.1);
        let mut sim = doc
            .stock_playback(setup, stock, CutOptions::default())
            .unwrap();
        assert_eq!(
            sim.seek(sim.command_count(), true).unwrap(),
            sim.command_count()
        );
        assert!((sim.current().volume() - 120.).abs() < 1e-8);
        assert!(sim.steps().iter().all(|s| s.contacts.is_empty()));
    }

    #[test]
    fn automatic_pocketing_stops_at_each_floor_and_never_cuts_the_part_outline() {
        use crate::toolpath::MoveKind;
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::Vector3;
        let mgr = TemporaryBRepManager::get();
        let block = |center, l, w, h| {
            mgr.create_box(
                &OrientedBoundingBox3D::create(
                    center,
                    Vector3::new(1., 0., 0.),
                    Vector3::new(0., 1., 0.),
                    l,
                    w,
                    h,
                )
                .unwrap(),
            )
            .unwrap()
        };
        let mut part = block(Point3::new(5., 3., 2.), 10., 6., 4.);
        for (x, floor) in [(2.5, 1.), (7.5, 2.5)] {
            let cutter = block(Point3::new(x, 3., (5. + floor) / 2.), 3., 3., 5. - floor);
            assert!(
                mgr.boolean_operation(Some(&mut part), Some(&cutter), 0)
                    .unwrap()
            );
        }
        let mut model = InMemoryModel::new();
        let part = model.add_brep_body("solid", &part);
        let mut doc = CamDocument::new();
        let mut s = doc.create_setup_input(OperationTypes::MillingOperation);
        s.models = vec![part];
        let setup = doc.add_setup(s).unwrap();
        let mut input = doc.create_operation_input("pocket2d").unwrap();
        let GeometryValue::Contours(c) = input.parameters.geometry_mut("contours").unwrap() else {
            panic!()
        };
        let crate::selection::CurveSelectionKind::PocketRecognition(cfg) =
            c.create_new_pocket_recognition_selection().kind_mut()
        else {
            panic!()
        };
        cfg.is_setup_model_selected = true;
        let op = doc.add_operation(setup, input, &model).unwrap();
        doc.generate_toolpath(&[op], &model).unwrap();
        let mut low = [f64::INFINITY; 2];
        for m in &doc.toolpath(op).expect("machining pass").moves {
            if m.kind == MoveKind::Linear {
                let [x, y, z] = m.target;
                let j = usize::from(x > 5.);
                assert!((x - [2.5, 7.5][j]).abs() < 1.5 && (y - 3.).abs() < 1.5);
                low[j] = low[j].min(z);
            }
        }
        assert_eq!(low, [1., 2.5]);
    }
    #[test]
    fn thread_tool_pitch_controls_axial_travel_per_turn() {
        use crate::model::{EntityKind, ModelEntity};
        use crate::toolpath::MoveKind;
        let (mut doc, mut model, setup) = doc_with_box();
        let edge = EntityRef::new(EntityKind::BRepEdge, "wall");
        let curve = (0..16)
            .map(|n| {
                let a = std::f64::consts::TAU * f64::from(n) / 16.;
                Point3::new(3. + a.cos(), 2. + a.sin(), 2.)
            })
            .collect();
        model.insert(
            edge.clone(),
            ModelEntity {
                curve,
                ..ModelEntity::default()
            },
        );
        let mut input = doc.create_operation_input("thread").unwrap();
        let GeometryValue::Contours(c) = input.parameters.geometry_mut("contours").unwrap() else {
            panic!()
        };
        c.create_new_chain_selection()
            .set_input_geometry(vec![edge])
            .unwrap();
        let id = doc.add_operation(setup, input, &model).unwrap();
        // The milling setup has 1 mm of top stock above the 20 mm part.
        let mut mill = Tool::new("thread-mill", ToolType::ThreadMill);
        mill.geometry.cutter_diameter = 0.8;
        mill.geometry.thread_pitch = 0.125;
        doc.set_tool(id, mill).unwrap();
        for pitch in [0.125, 0.25] {
            if pitch == 0.25 {
                doc.set_parameter_expression(id, "threadPitch", "2.5 mm")
                    .unwrap();
                assert!(!doc.is_toolpath_valid(id));
            }
            doc.generate_toolpath(&[id], &model).unwrap();
            let tp = doc.toolpath(id).unwrap();
            let mut from = tp.start;
            let mut depth = 0.;
            for m in &tp.moves {
                if let MoveKind::Arc { center, .. } = m.kind {
                    let dz = m.target[2] - from[2];
                    let length = crate::toolpath::move_length(from, m);
                    let turns = (length * length - dz * dz).sqrt() / (std::f64::consts::TAU * 0.6);
                    assert!((dz - turns * pitch).abs() < 1e-10);
                    assert!((center[0] - 3.).abs() < 1e-10);
                    depth += dz;
                }
                from = m.target;
            }
            assert!((depth - 2.1).abs() < 1e-9);
        }
    }

    #[test]
    fn facing_targets_model_top_and_links_each_level() {
        use crate::params::ParameterValue;
        use crate::toolpath::{MoveKind, movement};
        let (mut doc, model, s) = doc_with_box();
        let id = op(&mut doc, s, "face", &model);
        doc.set_parameter_expression(id, "tool_diameter", "12 mm")
            .unwrap();
        let settings = &doc.object(id).unwrap().parameters;
        assert!((settings.float("stepover", &[]).unwrap() - 0.84).abs() < 1e-10);
        assert!((settings.float("passExtension", &[]).unwrap() - 0.601).abs() < 1e-10);
        for (depth, multiple, levels) in [(0, false, 1), (-4, false, 1), (-4, true, 5)] {
            doc.set_parameter_expression(id, "bottomHeight_offset", &format!("{depth} mm"))
                .unwrap();
            doc.set_parameter_value(id, "useMultipleDepths", ParameterValue::Boolean(multiple))
                .unwrap();
            doc.generate_toolpath(&[id], &model).unwrap();
            let tp = doc.toolpath(id).unwrap();
            assert!((tp.start[2] - 3.6).abs() < 1e-10);
            let cuts: Vec<_> = tp
                .moves
                .iter()
                .filter(|m| matches!(m.movement, movement::CUTTING | movement::FINISH_CUTTING))
                .collect();
            assert_eq!(cuts.len(), 8 * levels);
            assert!((cuts.last().unwrap().target[2] - 2. - f64::from(depth) / 10.).abs() < 1e-9);
            let links: Vec<_> = tp
                .moves
                .iter()
                .filter(|m| m.movement == movement::LINK_TRANSITION)
                .collect();
            assert_eq!(links.len(), 7 * levels);
            for (i, m) in links.iter().take(7).enumerate() {
                assert!(matches!(m.kind,MoveKind::Arc{clockwise,..} if clockwise==(i%2==0)));
            }
            assert!((cuts[0].target[0] + 0.701).abs() < 1e-9);
            assert!((cuts[1].target[0] - 10.701).abs() < 1e-9);
        }
    }

    #[test]
    fn default_names_use_titles_and_a_counter_that_only_goes_up() {
        let (mut doc, model, s1) = doc_with_box();
        assert_eq!(doc.object(s1).unwrap().name, "Setup1");
        let s2 = doc
            .add_setup(doc.create_setup_input(OperationTypes::MillingOperation))
            .unwrap();
        assert_eq!(doc.object(s2).unwrap().name, "Setup2");
        doc.delete(s1).unwrap();
        let s3 = doc
            .add_setup(doc.create_setup_input(OperationTypes::MillingOperation))
            .unwrap();
        assert_eq!(doc.object(s3).unwrap().name, "Setup3");
        let a = op(&mut doc, s2, "adaptive2d", &model);
        assert_eq!(doc.object(a).unwrap().name, "2D Adaptive Roughing1");
        let c = op(&mut doc, s2, "contour3d", &model);
        assert_eq!(doc.object(c).unwrap().name, "3D Contour1");
        // A taken name uses up a number.
        doc.set_name(a, "Face2").unwrap();
        let f = op(&mut doc, s2, "face", &model);
        assert_eq!(doc.object(f).unwrap().name, "Face1");
        let f2 = op(&mut doc, s2, "face", &model);
        assert_eq!(doc.object(f2).unwrap().name, "Face3");
        let nc = doc.add_nc_program(doc.create_nc_program_input()).unwrap();
        assert_eq!(doc.object(nc).unwrap().name, "NCProgram1");
        let folder = doc.add_folder(s2, "").unwrap();
        assert_eq!(doc.object(folder).unwrap().name, "Folder1");
    }

    #[test]
    fn rename_and_copy_names() {
        let (mut doc, model, s) = doc_with_box();
        let f1 = op(&mut doc, s, "face", &model);
        let f2 = op(&mut doc, s, "face", &model);
        doc.set_name(f2, "Face1").unwrap();
        assert_eq!(doc.object(f2).unwrap().name, "Face11");
        doc.set_name(f2, "Face2").unwrap();
        assert_eq!(doc.object(f2).unwrap().name, "Face2");
        let c = doc.duplicate(f1).unwrap();
        assert_eq!(doc.object(c).unwrap().name, "Face1 (2)");
        let c2 = doc.duplicate(c).unwrap();
        assert_eq!(doc.object(c2).unwrap().name, "Face1 (3)");
        // After 25 taken candidates the requested name is stored as a duplicate.
        let x = op(&mut doc, s, "face", &model);
        for i in 1..=25 {
            let o = op(&mut doc, s, "face", &model);
            doc.set_name(o, &format!("Busy{i}")).unwrap();
        }
        let busy = op(&mut doc, s, "face", &model);
        doc.set_name(busy, "Busy").unwrap();
        doc.set_name(x, "Busy").unwrap();
        assert_eq!(doc.object(x).unwrap().name, "Busy");
    }

    #[test]
    fn parent_setup_groups_and_machines() {
        let (mut doc, _model, s1) = doc_with_box();
        let mut input = doc.create_setup_input(OperationTypes::MillingOperation);
        input.machine = Some(machine("milling"));
        let s2 = doc.add_setup(input).unwrap();
        let mut input = doc.create_setup_input(OperationTypes::MillingOperation);
        input.is_using_previous_setup_data = true;
        let s3 = doc.add_setup(input).unwrap();
        assert_eq!(
            doc.all_machines().len(),
            1,
            "a shared stored machine is one entry"
        );
        assert!(doc.machine(s3).is_some());
        assert_eq!(
            doc.object(s3).unwrap().stock_mode,
            SetupStockModes::PreviousSetupStock
        );

        let g = doc
            .add_setup_group(
                "",
                OperationTypes::MillingOperation,
                &[s1, s2],
                Some(machine("milling")),
            )
            .unwrap();
        assert_eq!(doc.object(g).unwrap().name, "Setup Group1");
        assert_eq!(doc.all_machines().len(), 2);
        assert_eq!(doc.setups(), [s1, s2, s3]);
        assert_eq!(doc.parent_setup(s1).unwrap(), Some(s1));
        assert_eq!(
            doc.parent_setup(g).unwrap_err().code,
            ErrorCode::InternalValidation
        );
        let nc = doc.add_nc_program(doc.create_nc_program_input()).unwrap();
        assert_eq!(doc.parent_setup(nc).unwrap(), None);
        assert!(!doc.setup_group_add_setup(g, s3));
        assert!(!doc.setup_group_remove_setup(g, s1));
        assert_eq!(doc.children(g).unwrap(), [s1, s2]);
    }

    #[test]
    fn creation_checks() {
        let (mut doc, model, s) = doc_with_box();
        doc.add_folder(s, "F").unwrap();
        assert_eq!(
            doc.add_folder(s, "F").unwrap_err().code,
            ErrorCode::BadApiCall
        );
        let input = doc.create_operation_input("turning_face").unwrap();
        assert_eq!(
            doc.add_operation(s, input, &model).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert!(doc.create_operation_input("folder").is_err());

        let additive = doc.create_setup_input(OperationTypes::AdditiveOperation);
        assert_eq!(
            doc.add_setup(additive).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        let mut plain = doc.create_setup_input(OperationTypes::AdditiveOperation);
        plain.machine = Some(machine("milling"));
        let not_ready = doc.add_setup(plain).unwrap();
        let names: Vec<&str> = doc
            .compatible_strategies(not_ready)
            .unwrap()
            .iter()
            .map(|s| s.name)
            .collect();
        assert_eq!(names, ["feature_construction"]);
        let mut am = doc.create_setup_input(OperationTypes::AdditiveOperation);
        am.machine = Some(machine("additive"));
        let ready = doc.add_setup(am).unwrap();
        assert!(
            doc.compatible_strategies(ready)
                .unwrap()
                .iter()
                .any(|s| s.name == "bar_support")
        );
        let arrange = op(&mut doc, ready, "additive_arrange", &model);
        assert_eq!(doc.object(arrange).unwrap().name, "Additive Arrange");
        // Additive setups come with their body-preset and process-simulation containers.
        let preset = doc
            .additive_container_by_type(
                ready,
                CAMAdditiveContainerTypes::BodyPresetCAMAdditiveContainerType,
            )
            .unwrap()
            .unwrap();
        assert_eq!(doc.delete(preset).unwrap_err().code, ErrorCode::BadApiCall);
    }

    #[test]
    fn failed_expression_stays_stored_and_invalidates() {
        let (mut doc, model, s) = doc_with_box();
        let f = op(&mut doc, s, "face", &model);
        doc.generate_toolpath(&[f], &model).unwrap();
        assert!(doc.is_toolpath_valid(f));
        let e = doc
            .set_parameter_expression(f, "stepover", "1 +")
            .unwrap_err();
        assert_eq!(e.code, ErrorCode::BadApiCall);
        assert_eq!(
            doc.object(f)
                .unwrap()
                .parameters
                .item_by_name("stepover")
                .unwrap()
                .expression(),
            "1 +"
        );
        assert!(!doc.is_toolpath_valid(f));
    }

    #[test]
    fn generation_protection_and_validity() {
        let (mut doc, mut model, s) = doc_with_box();
        let f = op(&mut doc, s, "face", &model);
        let p = op(&mut doc, s, "pocket2d", &model);
        assert_eq!(
            doc.generate_toolpath(&[], &model).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        doc.set_protected(p, true).unwrap();
        assert_eq!(
            doc.generate_toolpath(&[p], &model).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert_eq!(
            doc.generate_toolpath(&[f, p], &model).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        // Through the setup the protected operation is skipped and the call succeeds.
        let before = doc.generation_counter;
        let fut = doc.generate_toolpath(&[s], &model).unwrap();
        assert!(fut.is_generation_completed());
        assert_eq!(fut.number_of_operations(), 2);
        assert_eq!(doc.generation_counter, before + 1);
        assert!(doc.is_toolpath_valid(f));
        assert!(doc.toolpath(p).is_none());
        assert_eq!(
            doc.operation_state(f).unwrap(),
            OperationStates::IsValidOperationState
        );
        assert_eq!(
            doc.operation_state(p).unwrap(),
            OperationStates::NoToolpathOperationState
        );
        // A design change invalidates generated toolpaths.
        model.add_box_body(
            "other",
            Point3::new(20.0, 0.0, 0.0),
            Point3::new(21.0, 1.0, 1.0),
        );
        assert!(!doc.check_toolpath(&[f], &model).unwrap());
        assert_eq!(
            doc.operation_state(f).unwrap(),
            OperationStates::IsInvalidOperationState
        );
        let fut = doc.generate_all_toolpaths(true, &model);
        assert_eq!(fut.number_of_operations(), 2);
        assert!(doc.check_toolpath(&[f], &model).unwrap());
        doc.clear_toolpath(&[f]).unwrap();
        assert!(doc.toolpath(f).is_none());
        // Suppressed operations are reported as such.
        doc.set_suppressed(f, true).unwrap();
        assert_eq!(
            doc.operation_state(f).unwrap(),
            OperationStates::SuppressedOperationState
        );
    }

    #[test]
    fn moves_copies_and_deletes() {
        let (mut doc, model, s) = doc_with_box();
        let s2 = doc
            .add_setup(doc.create_setup_input(OperationTypes::MillingOperation))
            .unwrap();
        let folder = doc.add_folder(s, "F").unwrap();
        let f = op(&mut doc, s, "face", &model);
        let c = op(&mut doc, s, "contour2d", &model);
        doc.move_into(f, folder).unwrap();
        assert_eq!(doc.children(s).unwrap(), [folder, c]);
        assert_eq!(doc.parent(f).unwrap(), Some(folder));
        doc.move_before(c, folder).unwrap();
        assert_eq!(doc.children(s).unwrap(), [c, folder]);
        assert_eq!(
            doc.move_into(s2, folder).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert_eq!(
            doc.move_into(folder, folder).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        let copy = doc.copy_into(folder, s2).unwrap();
        assert_eq!(doc.all_operations(Some(copy)).len(), 1);
        assert_ne!(doc.all_operations(Some(copy))[0], f);
        let mut nc_in = doc.create_nc_program_input();
        nc_in.operations = vec![f, c];
        let nc = doc.add_nc_program(nc_in).unwrap();
        doc.delete(folder).unwrap();
        assert!(doc.object(f).is_err());
        assert_eq!(doc.object(nc).unwrap().nc_operations, [c]);
    }

    #[test]
    fn document_tool_update_preserves_custom_feeds_until_requested_and_checks_every_use() {
        let (mut doc, model, setup) = doc_with_box();
        let mut tool = Tool::new("cutter", ToolType::FlatEndMill);
        let a = op(&mut doc, setup, "face", &model);
        let b = op(&mut doc, setup, "face", &model);
        for id in [a, b] {
            doc.set_tool(id, tool.clone()).unwrap();
        }
        doc.set_parameter_expression(a, "tool_feedCutting", "750")
            .unwrap();
        tool.geometry.cutter_diameter = 0.8;
        tool.preset_mut(0).unwrap().cutting_feed = 1280.;
        doc.update_tool(tool.clone(), false).unwrap();
        assert_eq!(
            doc.object(a)
                .unwrap()
                .parameters
                .float("tool_diameter", &[]),
            Some(0.8)
        );
        assert_eq!(
            doc.object(a)
                .unwrap()
                .parameters
                .item_by_name("tool_feedCutting")
                .unwrap()
                .expression(),
            "750"
        );
        doc.update_tool(tool.clone(), true).unwrap();
        assert_eq!(
            doc.object(a)
                .unwrap()
                .parameters
                .item_by_name("tool_feedCutting")
                .unwrap()
                .expression(),
            "1280"
        );
        doc.set_protected(b, true).unwrap();
        let before = doc.to_native().unwrap();
        tool.geometry.cutter_diameter = 1.;
        assert!(doc.update_tool(tool, true).is_err());
        assert_eq!(doc.to_native().unwrap(), before);
    }

    #[test]
    fn nc_program_takes_setup_program_name_and_orders_by_tool() {
        let (mut doc, model, s) = doc_with_box();
        doc.set_parameter_expression(s, "job_programName", "'4711'")
            .unwrap();
        let mut t1 = Tool::new("t1", ToolType::FlatEndMill);
        t1.number = 1;
        let mut t2 = Tool::new("t2", ToolType::FlatEndMill);
        t2.number = 2;
        let a = op(&mut doc, s, "face", &model);
        let b = op(&mut doc, s, "face", &model);
        let c = op(&mut doc, s, "face", &model);
        doc.set_tool(a, t1.clone()).unwrap();
        doc.set_tool(b, t2).unwrap();
        doc.set_tool(c, t1).unwrap();
        assert_eq!(doc.tool_library.count(), 2);
        doc.generate_toolpath(&[s], &model).unwrap();
        let mut input = doc.create_nc_program_input();
        input.operations = vec![s];
        let nc = doc.add_nc_program(input).unwrap();
        let p = &doc.object(nc).unwrap().parameters;
        assert_eq!(
            p.item_by_name("nc_program_name").unwrap().expression(),
            "'4711'"
        );
        assert_eq!(doc.nc_program_filtered_operations(nc).unwrap(), [a, b, c]);
        doc.set_parameter_expression(nc, "nc_program_orderByTool", "true")
            .unwrap();
        assert_eq!(doc.nc_program_filtered_operations(nc).unwrap(), [a, c, b]);
        doc.set_nc_program_operations(nc, vec![c, a, c]).unwrap();
        assert!(doc.set_nc_program_operations(nc, vec![b, nc]).is_err());
        assert_eq!(doc.expand(&[nc, a]), [c, a]);
        assert_eq!(doc.nc_program_filtered_operations(nc).unwrap(), [c, a]);
        let restored = CamDocument::from_native(&doc.to_native().unwrap()).unwrap();
        assert_eq!(restored.object(nc).unwrap().nc_operations, [c, a, c]);
        assert_eq!(restored.expand(&[nc]), [c, a]);
        let second = doc.add_nc_program(doc.create_nc_program_input()).unwrap();
        doc.set_name(second, "NCProgram1").unwrap();
        assert_eq!(doc.nc_program_by_name("NCProgram1"), Some(nc));
    }

    #[test]
    fn machining_time_patterns_and_machine_values() {
        let (mut doc, model, s) = doc_with_box();
        let pattern = doc.add_pattern(s, "", 3).unwrap();
        let f = op(&mut doc, pattern, "face", &model);
        doc.generate_toolpath(&[s], &model).unwrap();
        let once = doc.machining_time(&[f], 1.0, 1.0, 1.0).unwrap();
        let thrice = doc.machining_time(&[pattern], 1.0, 1.0, 1.0).unwrap();
        assert!(once.feed_distance > 0.0);
        assert!((thrice.feed_distance - 3.0 * once.feed_distance).abs() < 1e-9);
        let via_setup = doc.machining_time(&[s], 1.0, 1.0, 1.0).unwrap();
        assert_eq!(via_setup.feed_distance, thrice.feed_distance);
        let mut input = doc.create_nc_program_input();
        input.operations = vec![s];
        let nc = doc.add_nc_program(input).unwrap();
        let through_nc = doc.machining_time(&[nc], 1.0, 1.0, 1.0).unwrap();
        assert_eq!(through_nc.feed_distance, once.feed_distance);

        // Feed ratio from the machine halves the feed time; arguments make no difference.
        let mut m = machine("milling");
        m.machining.feedrate_ratio = 2.0;
        let id = doc.store_machine(Some(m));
        doc.object_mut(s).unwrap().machine = id;
        let fast = doc.machining_time(&[f], 9.0, 9.0, 9.0).unwrap();
        assert!((fast.total_feed_time * 2.0 - once.total_feed_time).abs() < 1e-9);
        assert_eq!(
            doc.machining_time(&[], 1.0, 1.0, 1.0).unwrap_err().code,
            ErrorCode::BadApiCall
        );
    }

    #[test]
    fn typed_values_through_the_document() {
        use crate::params::ParameterValue;
        let (mut doc, model, s) = doc_with_box();
        let f = op(&mut doc, s, "face", &model);
        doc.generate_toolpath(&[f], &model).unwrap();
        doc.set_parameter_value(
            f,
            "stepover",
            ParameterValue::Float {
                value: 0.35,
                value_type: Fv::LengthValueType,
            },
        )
        .unwrap();
        let p = &doc.object(f).unwrap().parameters;
        assert_eq!(p.item_by_name("stepover").unwrap().expression(), "3.5 mm");
        assert!((p.float("stepover", &[]).unwrap() - 0.35).abs() < 1e-12);
        assert!(!doc.is_toolpath_valid(f));
        assert_eq!(
            doc.set_parameter_value(f, "stepover", ParameterValue::Boolean(true))
                .unwrap_err()
                .code,
            ErrorCode::BadApiCall
        );
        doc.set_protected(f, true).unwrap();
        let e = doc
            .set_parameter_value(f, "stepover", ParameterValue::Integer(1))
            .unwrap_err();
        assert_eq!(e.code, ErrorCode::BadApiCall);
        assert_eq!(
            doc.object(f)
                .unwrap()
                .parameters
                .item_by_name("stepover")
                .unwrap()
                .expression(),
            "3.5 mm"
        );
    }

    #[test]
    fn refused_tool_assignment_leaves_the_library_alone() {
        let (mut doc, model, s) = doc_with_box();
        let f = op(&mut doc, s, "face", &model);
        doc.set_protected(f, true).unwrap();
        let t = Tool::new("t1", ToolType::FlatEndMill);
        assert_eq!(
            doc.set_tool(f, t.clone()).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert_eq!(doc.tool_library.count(), 0);
        assert!(doc.object(f).unwrap().tool.is_none());

        let mut input = doc.create_operation_input("adaptive2d").unwrap();
        assert!(input.tool().is_none() && input.reference_tool().is_none());
        input.set_tool(t.clone());
        input.set_reference_tool(t).unwrap();
        assert_eq!(input.tool().unwrap().guid, "t1");
        assert_eq!(
            input.tool_preset_id(),
            input
                .tool()
                .unwrap()
                .default_preset()
                .map(|p| p.id.as_str())
        );
        assert_eq!(input.reference_tool().unwrap().guid, "t1");
    }

    #[test]
    fn setup_events() {
        let (mut doc, _model, s1) = doc_with_box();
        let s2 = doc
            .add_setup(doc.create_setup_input(OperationTypes::MillingOperation))
            .unwrap();
        doc.activate(s1).unwrap();
        doc.activate(s2).unwrap();
        doc.delete(s2).unwrap();
        let kinds: Vec<SetupEventKind> = doc.events.iter().map(|e| e.kind).collect();
        use SetupEventKind as K;
        assert_eq!(
            kinds,
            [
                K::Created,
                K::Created,
                K::Activating,
                K::Activated,
                K::Deactivating,
                K::Deactivated,
                K::Activating,
                K::Activated,
                K::Destroying
            ]
        );
        assert_eq!(doc.active(), None);
    }
}
