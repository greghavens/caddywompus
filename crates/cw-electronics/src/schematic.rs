//! The schematic (§8): sheets, parts, placed gate instances and their pins.
//!
//! One [`Schematic`] owns every object of the schematic side of a design: its own
//! sheets and the sheets of its modules, parts, instances, instance pins, the net
//! graph ([`net`](crate::net)), modules ([`module`](crate::module)) and assembly
//! variants ([`variant`](crate::variant)). Objects reference each other by id
//! ([`ids`](crate::ids)), so deleting one object never disturbs a reference to another.
//!
//! Sheets belong either to the schematic itself or to one of its modules. A sheet's
//! `number` is its 1-based position among the sheets of the same owner; deleting a
//! sheet renumbers the later ones. Parts belong to the scope (schematic or module)
//! whose sheets hold their instances; part, instance and module-instance names are
//! unique within that scope (§2.4).
//!
//! Every creator and setter validates everything before it changes anything, so a
//! failed call leaves the schematic untouched (§2.3).

use crate::command::{CommandInterpreter, EcadCommandBatchResult, EcadCommandInput, execute_batch};
use crate::document::{DocumentType, EcadDrawing};
use crate::enums::{GateAddLevels, PinDirections, PinLengths, VerticalTextModes};
use crate::error::EcadError;
use crate::ids::{InstanceId, ModuleId, PartId, PinId, SheetId, VariantDefId};
use crate::layers::{Classes, DocumentKind, Error, Grid, Layers};
use crate::module::{Module, ModuleInstance, Port, PortInstance};
use crate::names::{part_instance_module_instance_name_ok, store_upper};
use crate::net::{Bus, BusDefinition, Junction, Label, Net, Segment, UnconnectMark, Wire};
use crate::units::{EcadPoint2D, coord_ok, is_schematic_angle};
use crate::variant::{Variant, VariantDef};

/// The default `xrefLabel` format (§8.1; the cross-reference label format setting).
pub const XREF_LABEL_DEFAULT: &str = "%F%N/%S.%C%R";

/// The default `xrefPart` format (§8.1; the part cross-reference format setting).
pub const XREF_PART_DEFAULT: &str = "/%S.%C%R";

/// The sheet limit of a schematic plus its modules (§8.2). The limit depends on the
/// licence tier; caddywompus runs without cloud licensing and grants the highest tier,
/// 999 sheets. Adding a sheet is allowed while the schematic sheets plus every module
/// sheet plus the new one stay within the limit.
pub const DEFAULT_SHEET_LIMIT: usize = 999;

// ------------------------------------------------------------- id lookup --

/// An object with an id (lookups by id over the schematic's tables).
pub(crate) trait Keyed {
    type Key: Copy + Eq;
    fn key(&self) -> Self::Key;
}

/// Position of the object with id `k` in `v`.
pub(crate) fn pos_of<T: Keyed>(v: &[T], k: T::Key) -> Option<usize> {
    v.iter().position(|x| x.key() == k)
}

/// The object with id `k`.
pub(crate) fn find<T: Keyed>(v: &[T], k: T::Key) -> Option<&T> {
    v.iter().find(|x| x.key() == k)
}

/// The object with id `k`, mutably.
pub(crate) fn find_mut<T: Keyed>(v: &mut [T], k: T::Key) -> Option<&mut T> {
    v.iter_mut().find(|x| x.key() == k)
}

macro_rules! keyed {
    ($($t:ty => $k:ty),* $(,)?) => {$(
        impl crate::schematic::Keyed for $t {
            type Key = $k;
            fn key(&self) -> $k {
                self.id
            }
        }
    )*};
}
pub(crate) use keyed;

keyed!(Sheet => SheetId, Part => PartId, Instance => InstanceId, InstancePin => PinId);

// ------------------------------------------------------- library boundary --

/// One symbol pin of a gate, in symbol coordinates (§8.5).
#[derive(Clone, Debug, PartialEq)]
pub struct PinSpec {
    /// Pin name (`GND@1` draws as `GND`, §2.4).
    pub name: String,
    /// Connection point, symbol-local X (internal units).
    pub x: i32,
    /// Connection point, symbol-local Y (internal units).
    pub y: i32,
    /// Direction the pin points away from the symbol body at its connection point,
    /// in degrees (0 = +X, 90 = +Y, 180, 270), before the instance transform.
    pub outward: i32,
    /// The pad names the device connects to this pin (§8.5 `padNumbers`).
    pub pad_numbers: Vec<String>,
    /// The electrical direction (§4); `NC` pins cannot be connected (§9.1).
    pub direction: PinDirections,
    /// The pin line length (§4 `PinLengths`); `addByPins` adds its enum value, in
    /// internal units, to the escape distance beyond the connection point.
    pub length: PinLengths,
}

/// One gate of a device set (§14.8 / §8.4): its add level and symbol pins.
#[derive(Clone, Debug, PartialEq)]
pub struct GateSpec {
    /// Gate name.
    pub name: String,
    /// Add level (§4 `GateAddLevels`).
    pub add_level: GateAddLevels,
    /// The gate symbol's pins.
    pub pins: Vec<PinSpec>,
    /// The frames drawn in the gate symbol, in symbol coordinates (§13.4).
    pub frames: Vec<crate::frame::Frame>,
}

/// One technology of a device (§14.10) with the value it gives the part, if any.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TechnologySpec {
    /// Technology name (`""` is the default technology).
    pub name: String,
    /// The value the technology gives the part, when the device defines one.
    pub value: Option<String>,
}

/// What `Instances.add` needs from a resolved library reference (§8.4).
#[derive(Clone, Debug, PartialEq)]
pub struct PartDefinition {
    /// The library the device set lives in.
    pub library: String,
    /// The device set name.
    pub device_set: String,
    /// The device name within the set.
    pub device: String,
    /// The name prefix generated part names start with.
    pub prefix: String,
    /// The library value used when no value is given.
    pub value: String,
    /// Whether the device set lets the user give the part a value (§11).
    pub user_value: bool,
    /// The technology of the reference.
    pub technology: String,
    /// Every technology of the device.
    pub technologies: Vec<TechnologySpec>,
    /// The package; empty when the device has none (§11).
    pub package: String,
    /// The gates, in device-set order.
    pub gates: Vec<GateSpec>,
}

/// The library side of `Instances.add` (§8.4): resolves a library search reference.
/// Fails when the reference is invalid, the component or its technology no longer
/// exists, or the library cannot be read.
pub trait PartSource {
    /// Resolves `reference` to the device data.
    fn resolve(&self, reference: &str) -> Result<PartDefinition, EcadError>;
}

// ---------------------------------------------------------------- objects --

/// A sheet (§8.2) of the schematic or of one of its modules.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Sheet {
    pub(crate) id: SheetId,
    pub(crate) owner: Option<ModuleId>,
    pub(crate) name: String,
    pub(crate) description: String,
    pub(crate) open_in_editor: bool,
}

impl Sheet {
    pub(crate) fn new(owner: Option<ModuleId>, name: String, description: String) -> Self {
        Self {
            id: SheetId::fresh(),
            owner,
            name,
            description,
            open_in_editor: false,
        }
    }

    /// The sheet's id.
    #[must_use]
    pub fn id(&self) -> SheetId {
        self.id
    }

    /// The module owning the sheet; `None` for a schematic sheet.
    #[must_use]
    pub fn owner(&self) -> Option<ModuleId> {
        self.owner
    }

    /// The sheet name (any text, not required to be unique).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The description.
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }

    /// The first line of the description.
    #[must_use]
    pub fn headline(&self) -> &str {
        self.description.lines().next().unwrap_or("")
    }

    /// Whether the sheet is open in the editor (deleting it is then refused).
    #[must_use]
    pub fn open_in_editor(&self) -> bool {
        self.open_in_editor
    }
}

/// A part (§8.3): one device placed in the design through one or more gate instances.
#[derive(Clone, Debug, PartialEq)]
pub struct Part {
    pub(crate) id: PartId,
    pub(crate) name: String,
    pub(crate) value: String,
    pub(crate) technology: String,
    pub(crate) definition: PartDefinition,
    pub(crate) variants: Vec<Variant>,
}

impl Part {
    /// The part's id.
    #[must_use]
    pub fn id(&self) -> PartId {
        self.id
    }

    /// The part name (stored upper case).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The part value.
    #[must_use]
    pub fn value(&self) -> &str {
        &self.value
    }

    /// The device set name.
    #[must_use]
    pub fn device_set(&self) -> &str {
        &self.definition.device_set
    }

    /// The device name.
    #[must_use]
    pub fn device(&self) -> &str {
        &self.definition.device
    }

    /// The package name (empty when the device has none).
    #[must_use]
    pub fn package(&self) -> &str {
        &self.definition.package
    }

    /// The part's technology.
    #[must_use]
    pub fn technology(&self) -> &str {
        &self.technology
    }

    /// Whether the device set accepts a user value.
    #[must_use]
    pub fn user_value(&self) -> bool {
        self.definition.user_value
    }

    /// The device data the part was created from.
    #[must_use]
    pub fn definition(&self) -> &PartDefinition {
        &self.definition
    }

    /// The part's assembly-variant settings (§11 `Part.variants`).
    #[must_use]
    pub fn variants(&self) -> &[Variant] {
        &self.variants
    }

    /// The add level of gate `gate` (case-insensitive), if the device has it.
    #[must_use]
    pub fn gate_add_level(&self, gate: &str) -> Option<GateAddLevels> {
        self.definition
            .gates
            .iter()
            .find(|g| g.name.eq_ignore_ascii_case(gate))
            .map(|g| g.add_level)
    }

    /// True for a supply part: every pin of the device is a supply pin.
    #[must_use]
    pub fn is_supply(&self) -> bool {
        let mut pins = self
            .definition
            .gates
            .iter()
            .flat_map(|g| g.pins.iter())
            .peekable();
        pins.peek().is_some() && pins.all(|p| p.direction == PinDirections::SupPinDirection)
    }
}

/// A placed gate of a part (§8.4).
#[derive(Clone, Debug, PartialEq)]
pub struct Instance {
    pub(crate) id: InstanceId,
    pub(crate) part: PartId,
    pub(crate) gate: String,
    pub(crate) sheet: SheetId,
    pub(crate) x: i32,
    pub(crate) y: i32,
    pub(crate) angle: f64,
    pub(crate) mirror: bool,
}

impl Instance {
    /// The instance's id.
    #[must_use]
    pub fn id(&self) -> InstanceId {
        self.id
    }

    /// The part the instance places a gate of.
    #[must_use]
    pub fn part(&self) -> PartId {
        self.part
    }

    /// The gate name.
    #[must_use]
    pub fn gate(&self) -> &str {
        &self.gate
    }

    /// The sheet holding the instance.
    #[must_use]
    pub fn sheet(&self) -> SheetId {
        self.sheet
    }

    /// Origin X.
    #[must_use]
    pub fn x(&self) -> i32 {
        self.x
    }

    /// Origin Y.
    #[must_use]
    pub fn y(&self) -> i32 {
        self.y
    }

    /// Rotation: 0, 90, 180 or 270.
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// Mirrored.
    #[must_use]
    pub fn mirror(&self) -> bool {
        self.mirror
    }

    /// Whether the attribute texts are detached; texts are not modelled, so never.
    #[must_use]
    pub fn smashed(&self) -> bool {
        false
    }

    /// Maps a symbol-local point through the instance transform: mirror (X negated)
    /// first, then the counter-clockwise rotation, then the translation.
    #[must_use]
    pub fn transform(&self, x: i32, y: i32) -> EcadPoint2D {
        let (rx, ry) = rotate_mirror(x, y, self.angle, self.mirror);
        EcadPoint2D::create(self.x.saturating_add(rx), self.y.saturating_add(ry))
    }
}

/// Applies mirror (X negated) then a counter-clockwise rotation by a multiple of 90°.
pub(crate) fn rotate_mirror(x: i32, y: i32, angle: f64, mirror: bool) -> (i32, i32) {
    let x = if mirror { -x } else { x };
    match angle as i32 {
        90 => (-y, x),
        180 => (-x, -y),
        270 => (y, -x),
        _ => (x, y),
    }
}

/// Rotates a direction (degrees, multiple of 90) the same way [`rotate_mirror`] maps
/// points.
pub(crate) fn rotate_direction(dir: i32, angle: f64, mirror: bool) -> i32 {
    let d = if mirror {
        (180 - dir).rem_euclid(360)
    } else {
        dir
    };
    (d + angle as i32).rem_euclid(360)
}

/// A pin of a placed instance (§8.5).
#[derive(Clone, Debug, PartialEq)]
pub struct InstancePin {
    pub(crate) id: PinId,
    pub(crate) instance: InstanceId,
    pub(crate) spec: PinSpec,
}

impl InstancePin {
    /// The pin's id.
    #[must_use]
    pub fn id(&self) -> PinId {
        self.id
    }

    /// The instance the pin belongs to.
    #[must_use]
    pub fn instance(&self) -> InstanceId {
        self.instance
    }

    /// The pin name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.spec.name
    }

    /// The pad names connected to the pin in the device.
    #[must_use]
    pub fn pad_numbers(&self) -> &[String] {
        &self.spec.pad_numbers
    }

    /// The electrical direction.
    #[must_use]
    pub fn direction(&self) -> PinDirections {
        self.spec.direction
    }

    /// The symbol pin data.
    #[must_use]
    pub fn spec(&self) -> &PinSpec {
        &self.spec
    }
}

/// The properties of `Instances.add` (§8.4). `""` means "use the default" for name,
/// value, gate and technology; a gate input (from
/// [`Schematic::create_gate_input`]) refuses an explicit name, value or technology.
#[derive(Clone, Debug, PartialEq)]
pub struct InstanceInput {
    /// Library search reference; empty for a gate input.
    pub reference: String,
    /// The existing part of a gate input.
    pub part: Option<PartId>,
    /// Placement origin, X and Y within ±640 000 000.
    pub position: EcadPoint2D,
    /// Part name; `""` takes the next free name from the device-set prefix.
    pub name: String,
    /// Part value; `""` takes the library value.
    pub value: String,
    /// 0, 90, 180 or 270.
    pub angle: f64,
    /// Mirrored.
    pub mirror: bool,
    /// Gate; `""` takes the first gate with add level Next, else the first Must or
    /// Always gate, else the first gate. Required for a gate input.
    pub gate: String,
    /// Technology; `""` takes the technology of the reference.
    pub technology: String,
}

impl InstanceInput {
    /// True for an input made by `createGateInput`.
    #[must_use]
    pub fn is_gate_input(&self) -> bool {
        self.part.is_some()
    }
}

// --------------------------------------------------------------- schematic --

/// The schematic document (§8.1).
#[derive(Clone, Debug, PartialEq)]
pub struct Schematic {
    pub(crate) drawing: EcadDrawing,
    pub(crate) description: String,
    pub(crate) checked: bool,
    pub(crate) xref_label: String,
    pub(crate) xref_part: String,
    pub(crate) always_vector_font: i32,
    pub(crate) vertical_text: VerticalTextModes,
    pub(crate) sheet_limit: usize,
    pub(crate) linked: bool,
    pub(crate) sheets: Vec<Sheet>,
    pub(crate) parts: Vec<Part>,
    pub(crate) instances: Vec<Instance>,
    pub(crate) pins: Vec<InstancePin>,
    pub(crate) nets: Vec<Net>,
    pub(crate) busses: Vec<Bus>,
    pub(crate) bus_definitions: Vec<BusDefinition>,
    pub(crate) segments: Vec<Segment>,
    pub(crate) wires: Vec<Wire>,
    pub(crate) junctions: Vec<Junction>,
    pub(crate) labels: Vec<Label>,
    pub(crate) unconnect_marks: Vec<UnconnectMark>,
    pub(crate) modules: Vec<Module>,
    pub(crate) module_instances: Vec<ModuleInstance>,
    pub(crate) ports: Vec<Port>,
    pub(crate) port_instances: Vec<PortInstance>,
    pub(crate) variant_defs: Vec<VariantDef>,
    pub(crate) active_variant: Option<VariantDefId>,
    pub(crate) layers: Layers,
    pub(crate) grid: Grid,
    pub(crate) classes: Classes,
    pub(crate) errors: Vec<Error>,
    pub(crate) frames: Vec<crate::frame::SheetFrame>,
    pub(crate) auto_junction: bool,
}

impl Schematic {
    /// A new schematic with one empty sheet and the §8.1 defaults.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        let mut s = Self {
            drawing: EcadDrawing::new(name, DocumentType::Sch),
            description: String::new(),
            checked: false,
            xref_label: XREF_LABEL_DEFAULT.to_owned(),
            xref_part: XREF_PART_DEFAULT.to_owned(),
            always_vector_font: 0,
            vertical_text: VerticalTextModes::UpVerticalTextMode,
            sheet_limit: DEFAULT_SHEET_LIMIT,
            linked: false,
            sheets: Vec::new(),
            parts: Vec::new(),
            instances: Vec::new(),
            pins: Vec::new(),
            nets: Vec::new(),
            busses: Vec::new(),
            bus_definitions: Vec::new(),
            segments: Vec::new(),
            wires: Vec::new(),
            junctions: Vec::new(),
            labels: Vec::new(),
            unconnect_marks: Vec::new(),
            modules: Vec::new(),
            module_instances: Vec::new(),
            ports: Vec::new(),
            port_instances: Vec::new(),
            variant_defs: Vec::new(),
            active_variant: None,
            layers: Layers::new(DocumentKind::Schematic),
            grid: Grid::new(DocumentKind::Schematic),
            classes: Classes::new(),
            errors: Vec::new(),
            frames: Vec::new(),
            auto_junction: true,
        };
        s.sheets
            .push(Sheet::new(None, String::new(), String::new()));
        s
    }

    /// The file name.
    #[must_use]
    pub fn name(&self) -> &str {
        self.drawing.name()
    }

    /// `createCommandInput()` (§6).
    #[must_use]
    pub fn create_command_input(&self) -> EcadCommandInput {
        self.drawing.create_command_input()
    }

    /// `executeCommands(input)` (§6) through a command interpreter.
    pub fn execute_commands(
        &mut self,
        input: &EcadCommandInput,
        interpreter: &mut impl CommandInterpreter<Schematic>,
    ) -> EcadCommandBatchResult {
        execute_batch(self, interpreter, input)
    }

    /// The description.
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }

    /// Sets the description.
    pub fn set_description(&mut self, description: impl Into<String>) {
        self.description = description.into();
    }

    /// The first line of the description.
    #[must_use]
    pub fn headline(&self) -> &str {
        self.description.lines().next().unwrap_or("")
    }

    /// Whether ERC ran recently.
    #[must_use]
    pub fn checked(&self) -> bool {
        self.checked
    }

    /// The cross-reference label format.
    #[must_use]
    pub fn xref_label(&self) -> &str {
        &self.xref_label
    }

    /// Sets the cross-reference label format.
    pub fn set_xref_label(&mut self, format: impl Into<String>) {
        self.xref_label = format.into();
    }

    /// The part cross-reference format.
    #[must_use]
    pub fn xref_part(&self) -> &str {
        &self.xref_part
    }

    /// Sets the part cross-reference format.
    pub fn set_xref_part(&mut self, format: impl Into<String>) {
        self.xref_part = format.into();
    }

    /// Non-zero forces the vector font for every text.
    #[must_use]
    pub fn always_vector_font(&self) -> i32 {
        self.always_vector_font
    }

    /// Sets the vector-font override.
    pub fn set_always_vector_font(&mut self, value: i32) {
        self.always_vector_font = value;
    }

    /// The vertical text reading direction.
    #[must_use]
    pub fn vertical_text(&self) -> VerticalTextModes {
        self.vertical_text
    }

    /// Sets the vertical text reading direction.
    pub fn set_vertical_text(&mut self, mode: VerticalTextModes) {
        self.vertical_text = mode;
    }

    /// The sheet limit (schematic plus module sheets).
    #[must_use]
    pub fn sheet_limit(&self) -> usize {
        self.sheet_limit
    }

    /// Whether a board is linked (set by [`EcadDesign`](crate::document::EcadDesign)).
    #[must_use]
    pub fn linked(&self) -> bool {
        self.linked
    }

    /// The auto-junction preference (on by default): when on, routing adds a
    /// junction dot where three or more connections of the routed net meet and
    /// removes a dot at a path point left with two or fewer.
    #[must_use]
    pub fn auto_junction(&self) -> bool {
        self.auto_junction
    }

    /// Turns the auto-junction preference on or off.
    pub fn set_auto_junction(&mut self, on: bool) {
        self.auto_junction = on;
    }

    /// The layer table.
    #[must_use]
    pub fn layers(&self) -> &Layers {
        &self.layers
    }

    /// The layer table, mutably.
    pub fn layers_mut(&mut self) -> &mut Layers {
        &mut self.layers
    }

    /// The grid.
    #[must_use]
    pub fn grid(&self) -> &Grid {
        &self.grid
    }

    /// The grid, mutably.
    pub fn grid_mut(&mut self) -> &mut Grid {
        &mut self.grid
    }

    /// The net classes.
    #[must_use]
    pub fn classes(&self) -> &Classes {
        &self.classes
    }

    /// The net classes, mutably.
    pub fn classes_mut(&mut self) -> &mut Classes {
        &mut self.classes
    }

    /// `Class.deleteMe` on the schematic: never class 0, never a class a net uses.
    pub fn delete_class(&mut self, number: usize) -> Result<(), EcadError> {
        let used = self.nets.iter().any(|n| n.class == number);
        self.classes.delete(number, used)
    }

    /// `Layer.deleteMe` on the schematic: only an unlocked user layer (nothing of
    /// the schematic model is drawn on user layers).
    pub fn delete_layer(&mut self, number: usize) -> Result<(), EcadError> {
        self.layers.delete(number, false)
    }

    /// The ERC findings.
    #[must_use]
    pub fn errors(&self) -> &[Error] {
        &self.errors
    }

    /// Records an ERC finding (the checker's output).
    pub fn push_error(&mut self, error: Error) {
        self.errors.push(error);
    }

    // ------------------------------------------------------------- sheets --

    /// The schematic's own sheets, in number order.
    #[must_use]
    pub fn sheets(&self) -> Vec<&Sheet> {
        self.sheets_of(None)
    }

    /// The sheets of `owner` (`None` = the schematic), in number order.
    #[must_use]
    pub fn sheets_of(&self, owner: Option<ModuleId>) -> Vec<&Sheet> {
        self.sheets.iter().filter(|s| s.owner == owner).collect()
    }

    /// The sheet with id `id`.
    #[must_use]
    pub fn sheet(&self, id: SheetId) -> Option<&Sheet> {
        find(&self.sheets, id)
    }

    /// The schematic sheet with 1-based number `number`.
    #[must_use]
    pub fn sheet_by_number(&self, number: usize) -> Option<&Sheet> {
        number
            .checked_sub(1)
            .and_then(|i| self.sheets_of(None).get(i).copied())
    }

    /// The 1-based number of a sheet among the sheets of its owner.
    #[must_use]
    pub fn sheet_number(&self, id: SheetId) -> Option<usize> {
        let owner = self.sheet(id)?.owner;
        self.sheets_of(owner)
            .iter()
            .position(|s| s.id == id)
            .map(|i| i + 1)
    }

    /// `Sheets.itemByName` (§8.2): exact, case-sensitive; the first match wins.
    #[must_use]
    pub fn sheet_by_name(&self, name: &str) -> Option<&Sheet> {
        self.sheets_of(None).into_iter().find(|s| s.name == name)
    }

    /// Every sheet of the design (schematic and module sheets).
    pub(crate) fn total_sheet_count(&self) -> usize {
        self.sheets.len()
    }

    /// Refuses when one more sheet would exceed the sheet limit.
    pub(crate) fn check_sheet_room(&self) -> Result<(), EcadError> {
        if self.total_sheet_count() + 1 > self.sheet_limit {
            return Err(EcadError::caller(format!(
                "the schematic and its modules already hold the maximum of {} sheets",
                self.sheet_limit
            )));
        }
        Ok(())
    }

    /// `Sheets.add(name, description)` (§8.2): appends an empty sheet after the last
    /// one; its number is the new count. Any name is accepted.
    pub fn add_sheet(
        &mut self,
        name: impl Into<String>,
        description: impl Into<String>,
    ) -> Result<SheetId, EcadError> {
        self.check_sheet_room()?;
        let sheet = Sheet::new(None, name.into(), description.into());
        let id = sheet.id;
        self.sheets.push(sheet);
        Ok(id)
    }

    /// `Sheet.name` (rw): any text.
    pub fn set_sheet_name(
        &mut self,
        id: SheetId,
        name: impl Into<String>,
    ) -> Result<(), EcadError> {
        let sheet = find_mut(&mut self.sheets, id).ok_or_else(|| no_object("sheet"))?;
        sheet.name = name.into();
        Ok(())
    }

    /// `Sheet.description` (rw).
    pub fn set_sheet_description(
        &mut self,
        id: SheetId,
        description: impl Into<String>,
    ) -> Result<(), EcadError> {
        let sheet = find_mut(&mut self.sheets, id).ok_or_else(|| no_object("sheet"))?;
        sheet.description = description.into();
        Ok(())
    }

    /// Marks a sheet open or closed in the editor (the editor's bookkeeping).
    pub fn set_sheet_open_in_editor(&mut self, id: SheetId, open: bool) -> Result<(), EcadError> {
        let sheet = find_mut(&mut self.sheets, id).ok_or_else(|| no_object("sheet"))?;
        sheet.open_in_editor = open;
        Ok(())
    }

    /// `Sheet.deleteMe` (§8.2): deletes everything on the sheet (wires, nets, buses,
    /// labels, junctions, instances, module instances); parts whose instances were all
    /// on it go too; nets present on other sheets survive there; its ERC findings are
    /// removed and later sheets (and the findings' sheet numbers) renumber down.
    ///
    /// Refused when the sheet is the only one, open in the editor, a module sheet,
    /// holds a locked object, holds a Must gate of a part that still has gates on
    /// other sheets, or — on a linked board — holds a gate of a part that also has
    /// gates on other sheets.
    pub fn delete_sheet(&mut self, id: SheetId) -> Result<(), EcadError> {
        let sheet = self.sheet(id).ok_or_else(|| no_object("sheet"))?;
        if sheet.owner.is_some() {
            return Err(EcadError::caller(
                "a module sheet is deleted together with its module",
            ));
        }
        if self.sheets_of(None).len() == 1 {
            return Err(EcadError::caller("the only sheet cannot be deleted"));
        }
        if sheet.open_in_editor {
            return Err(EcadError::caller("the sheet is open in the editor"));
        }
        let number = self.sheet_number(id).unwrap_or(0);
        if self.sheet_has_locked_net_objects(id) || self.sheet_has_locked_module_instances(id) {
            return Err(EcadError::caller("an object on the sheet is locked"));
        }
        for inst in self.instances.iter().filter(|i| i.sheet == id) {
            let elsewhere = self
                .instances
                .iter()
                .any(|o| o.part == inst.part && o.sheet != id);
            if !elsewhere {
                continue;
            }
            let part = self.part(inst.part).ok_or_else(|| no_object("part"))?;
            if part.gate_add_level(&inst.gate) == Some(GateAddLevels::MustGateAddLevel) {
                return Err(EcadError::caller(format!(
                    "gate {} of part {} must stay placed while the part has gates on other sheets",
                    inst.gate, part.name
                )));
            }
            if self.linked {
                return Err(EcadError::caller(format!(
                    "part {} has gates on other sheets and the board is linked",
                    part.name
                )));
            }
        }

        self.purge_sheet_net_objects(id);
        self.purge_sheet_module_instances(id);
        let doomed: Vec<InstanceId> = self
            .instances
            .iter()
            .filter(|i| i.sheet == id)
            .map(|i| i.id)
            .collect();
        for inst in doomed {
            self.remove_instance_objects(inst);
        }
        self.remove_parts_without_instances();
        self.frames.retain(|f| f.sheet != id);
        let number = i32::try_from(number).unwrap_or(i32::MAX);
        self.errors.retain(|e| e.sheet != number);
        for e in &mut self.errors {
            if e.sheet > number {
                e.sheet -= 1;
            }
        }
        if let Some(p) = pos_of(&self.sheets, id) {
            self.sheets.remove(p);
        }
        Ok(())
    }

    // -------------------------------------------------------------- parts --

    /// Every part of the design (schematic and module parts).
    #[must_use]
    pub fn all_parts(&self) -> &[Part] {
        &self.parts
    }

    /// `Schematic.parts` (§8.3): the parts placed on schematic sheets.
    #[must_use]
    pub fn parts(&self) -> Vec<&Part> {
        self.parts_in_scope(None)
    }

    /// The parts of scope `owner` (`None` = the schematic, else a module).
    #[must_use]
    pub fn parts_in_scope(&self, owner: Option<ModuleId>) -> Vec<&Part> {
        self.parts
            .iter()
            .filter(|p| self.part_scope(p.id) == Some(owner))
            .collect()
    }

    /// `Sheet.parts` (§8.2): the parts with an instance on sheet `sheet`.
    #[must_use]
    pub fn sheet_parts(&self, sheet: SheetId) -> Vec<&Part> {
        self.parts
            .iter()
            .filter(|p| {
                self.instances
                    .iter()
                    .any(|i| i.part == p.id && i.sheet == sheet)
            })
            .collect()
    }

    /// The part with id `id`.
    #[must_use]
    pub fn part(&self, id: PartId) -> Option<&Part> {
        find(&self.parts, id)
    }

    /// `Parts.itemByName` on the schematic (case-insensitive).
    #[must_use]
    pub fn part_by_name(&self, name: &str) -> Option<&Part> {
        self.parts()
            .into_iter()
            .find(|p| p.name.eq_ignore_ascii_case(name))
    }

    /// The scope a part belongs to: the owner of the sheets holding its instances.
    pub(crate) fn part_scope(&self, part: PartId) -> Option<Option<ModuleId>> {
        let inst = self.instances.iter().find(|i| i.part == part)?;
        self.sheet(inst.sheet).map(|s| s.owner)
    }

    /// Whether `name` is taken by a part or module instance of scope `owner`
    /// (case-insensitive), ignoring part `skip_part` and module instance
    /// `skip_module_instance`.
    pub(crate) fn name_taken(
        &self,
        owner: Option<ModuleId>,
        name: &str,
        skip_part: Option<PartId>,
        skip_module_instance: Option<crate::ids::ModuleInstanceId>,
    ) -> bool {
        let part_clash = self.parts.iter().any(|p| {
            Some(p.id) != skip_part
                && self.part_scope(p.id) == Some(owner)
                && p.name.eq_ignore_ascii_case(name)
        });
        let mi_clash = self.module_instances.iter().any(|m| {
            Some(m.id) != skip_module_instance
                && self.sheet(m.sheet).map(|s| s.owner) == Some(owner)
                && m.name.eq_ignore_ascii_case(name)
        });
        part_clash || mi_clash
    }

    /// `Part.name` (rw): upper-cased; no space, `;`, `:` or `&`; unique in its scope.
    pub fn set_part_name(&mut self, id: PartId, name: impl Into<String>) -> Result<(), EcadError> {
        let name = name.into();
        let scope = self.part_scope(id).ok_or_else(|| no_object("part"))?;
        if self.part(id).is_some_and(Part::is_supply) {
            return Err(EcadError::caller("a supply part cannot be renamed"));
        }
        validate_part_name(&name)?;
        if self.name_taken(scope, &name, Some(id), None) {
            return Err(EcadError::caller(format!(
                "the name {name:?} is already in use"
            )));
        }
        if let Some(p) = find_mut(&mut self.parts, id) {
            p.name = store_upper(&name);
        }
        Ok(())
    }

    /// `Part.value` (rw): a non-empty value different from the library value needs a
    /// device set with a user value.
    pub fn set_part_value(
        &mut self,
        id: PartId,
        value: impl Into<String>,
    ) -> Result<(), EcadError> {
        let value = value.into();
        let part = self.part(id).ok_or_else(|| no_object("part"))?;
        if !part.definition.user_value && value != part.definition.value && !value.is_empty() {
            return Err(EcadError::caller(format!(
                "part {} has no user-definable value",
                part.name
            )));
        }
        if let Some(p) = find_mut(&mut self.parts, id) {
            p.value = value;
        }
        Ok(())
    }

    /// `Part.deleteMe` (§8.3): deletes every instance on every sheet with its net
    /// connections, the part's variant settings and the part; nets and wires stay.
    pub fn delete_part(&mut self, id: PartId) -> Result<(), EcadError> {
        if self.part(id).is_none() {
            return Err(no_object("part"));
        }
        let doomed: Vec<InstanceId> = self
            .instances
            .iter()
            .filter(|i| i.part == id)
            .map(|i| i.id)
            .collect();
        for inst in doomed {
            self.remove_instance_objects(inst);
        }
        if let Some(p) = pos_of(&self.parts, id) {
            self.parts.remove(p);
        }
        Ok(())
    }

    fn remove_parts_without_instances(&mut self) {
        let instances = &self.instances;
        self.parts
            .retain(|p| instances.iter().any(|i| i.part == p.id));
    }

    // ---------------------------------------------------------- instances --

    /// Every placed instance.
    #[must_use]
    pub fn instances(&self) -> &[Instance] {
        &self.instances
    }

    /// The instance with id `id`.
    #[must_use]
    pub fn instance(&self, id: InstanceId) -> Option<&Instance> {
        find(&self.instances, id)
    }

    /// `Sheet.instances`: the instances on sheet `sheet`.
    #[must_use]
    pub fn sheet_instances(&self, sheet: SheetId) -> Vec<&Instance> {
        self.instances.iter().filter(|i| i.sheet == sheet).collect()
    }

    /// The instances of a part (`Part.instances`).
    #[must_use]
    pub fn part_instances(&self, part: PartId) -> Vec<&Instance> {
        self.instances.iter().filter(|i| i.part == part).collect()
    }

    /// `Instance.xrefs`: the part's other instances.
    #[must_use]
    pub fn instance_xrefs(&self, id: InstanceId) -> Vec<&Instance> {
        let Some(inst) = self.instance(id) else {
            return Vec::new();
        };
        self.instances
            .iter()
            .filter(|i| i.part == inst.part && i.id != id)
            .collect()
    }

    /// `Instance.name`: the part name, followed by the gate name when the gate has
    /// add level Request or the device has more than one gate of another level.
    #[must_use]
    pub fn instance_name(&self, id: InstanceId) -> Option<String> {
        let inst = self.instance(id)?;
        let part = self.part(inst.part)?;
        let counted = part
            .definition
            .gates
            .iter()
            .filter(|g| g.add_level != GateAddLevels::RequestGateAddLevel)
            .count();
        let request = part.gate_add_level(&inst.gate) == Some(GateAddLevels::RequestGateAddLevel);
        Some(if request || counted > 1 {
            format!("{}{}", part.name, inst.gate)
        } else {
            part.name.clone()
        })
    }

    /// `Instances.itemByName` (case-insensitive) among the instances of a sheet.
    #[must_use]
    pub fn sheet_instance_by_name(&self, sheet: SheetId, name: &str) -> Option<&Instance> {
        self.instances.iter().find(|i| {
            i.sheet == sheet
                && self
                    .instance_name(i.id)
                    .is_some_and(|n| n.eq_ignore_ascii_case(name))
        })
    }

    /// `Instance.name` (rw): renames the part the instance belongs to.
    pub fn set_instance_name(
        &mut self,
        id: InstanceId,
        name: impl Into<String>,
    ) -> Result<(), EcadError> {
        let part = self.instance(id).ok_or_else(|| no_object("instance"))?.part;
        self.set_part_name(part, name)
    }

    /// `Instance.value` (the part's value).
    #[must_use]
    pub fn instance_value(&self, id: InstanceId) -> Option<&str> {
        let inst = self.instance(id)?;
        self.part(inst.part).map(Part::value)
    }

    /// `Instance.value` (rw): sets the part's value.
    pub fn set_instance_value(
        &mut self,
        id: InstanceId,
        value: impl Into<String>,
    ) -> Result<(), EcadError> {
        let part = self.instance(id).ok_or_else(|| no_object("instance"))?.part;
        self.set_part_value(part, value)
    }

    /// `Instance.angle` (rw): 0, 90, 180 or 270; the pins move with the instance.
    pub fn set_instance_angle(&mut self, id: InstanceId, angle: f64) -> Result<(), EcadError> {
        if !is_schematic_angle(angle) {
            return Err(EcadError::caller(format!(
                "the angle {angle} is not one of 0, 90, 180, 270"
            )));
        }
        let inst = find_mut(&mut self.instances, id).ok_or_else(|| no_object("instance"))?;
        inst.angle = angle;
        Ok(())
    }

    /// `Instance.mirror` (rw).
    pub fn set_instance_mirror(&mut self, id: InstanceId, mirror: bool) -> Result<(), EcadError> {
        let inst = find_mut(&mut self.instances, id).ok_or_else(|| no_object("instance"))?;
        inst.mirror = mirror;
        Ok(())
    }

    /// `Instance.x`/`y` (rw): within ±640 000 000.
    pub fn set_instance_position(
        &mut self,
        id: InstanceId,
        position: EcadPoint2D,
    ) -> Result<(), EcadError> {
        check_point(position)?;
        let inst = find_mut(&mut self.instances, id).ok_or_else(|| no_object("instance"))?;
        inst.x = position.x();
        inst.y = position.y();
        Ok(())
    }

    // --------------------------------------------------------------- pins --

    /// The pin with id `id`.
    #[must_use]
    pub fn pin(&self, id: PinId) -> Option<&InstancePin> {
        find(&self.pins, id)
    }

    /// `Instance.pins`: the pins of an instance, in symbol order.
    #[must_use]
    pub fn instance_pins(&self, instance: InstanceId) -> Vec<&InstancePin> {
        self.pins
            .iter()
            .filter(|p| p.instance == instance)
            .collect()
    }

    /// `InstancePins.item(i)` (§8.5): out of range is an error, not null.
    pub fn instance_pin_item(
        &self,
        instance: InstanceId,
        i: usize,
    ) -> Result<&InstancePin, EcadError> {
        self.instance_pins(instance)
            .get(i)
            .copied()
            .ok_or_else(|| EcadError::caller(format!("instance pin index {i} is out of range")))
    }

    /// `InstancePins.itemByName` (case-insensitive).
    #[must_use]
    pub fn instance_pin_by_name(&self, instance: InstanceId, name: &str) -> Option<&InstancePin> {
        self.instance_pins(instance)
            .into_iter()
            .find(|p| p.spec.name.eq_ignore_ascii_case(name))
    }

    /// `InstancePins.itemByNumber` (§8.5): matches any token of the pad-number list.
    #[must_use]
    pub fn instance_pin_by_number(
        &self,
        instance: InstanceId,
        pad_number: &str,
    ) -> Option<&InstancePin> {
        self.instance_pins(instance).into_iter().find(|p| {
            p.spec
                .pad_numbers
                .iter()
                .flat_map(|s| s.split([' ', ',']))
                .any(|t| !t.is_empty() && t.eq_ignore_ascii_case(pad_number))
        })
    }

    /// `InstancePin.position`: the connection point in sheet coordinates.
    #[must_use]
    pub fn pin_position(&self, id: PinId) -> Option<EcadPoint2D> {
        let pin = self.pin(id)?;
        let inst = self.instance(pin.instance)?;
        Some(inst.transform(pin.spec.x, pin.spec.y))
    }

    /// The direction a pin points away from its symbol, on the sheet (degrees).
    #[must_use]
    pub fn pin_outward(&self, id: PinId) -> Option<i32> {
        let pin = self.pin(id)?;
        let inst = self.instance(pin.instance)?;
        Some(rotate_direction(pin.spec.outward, inst.angle, inst.mirror))
    }

    /// The sheet a pin lies on.
    #[must_use]
    pub fn pin_sheet(&self, id: PinId) -> Option<SheetId> {
        let pin = self.pin(id)?;
        self.instance(pin.instance).map(|i| i.sheet)
    }

    // ----------------------------------------------------------- creators --

    /// `Instances.createInput(reference, position)` (§8.4): fails only when the
    /// reference is missing.
    pub fn create_input(
        &self,
        reference: Option<&str>,
        position: EcadPoint2D,
    ) -> Result<InstanceInput, EcadError> {
        let reference = reference.ok_or_else(|| EcadError::caller("the reference is null"))?;
        Ok(InstanceInput {
            reference: reference.to_owned(),
            part: None,
            position,
            name: String::new(),
            value: String::new(),
            angle: 0.0,
            mirror: false,
            gate: String::new(),
            technology: String::new(),
        })
    }

    /// `Instances.createGateInput(part, gate, position)` (§8.4): fails only when a
    /// parameter is missing.
    pub fn create_gate_input(
        &self,
        part: Option<PartId>,
        gate: Option<&str>,
        position: EcadPoint2D,
    ) -> Result<InstanceInput, EcadError> {
        let part = part.ok_or_else(|| EcadError::caller("the part is null"))?;
        let gate = gate.ok_or_else(|| EcadError::caller("the gate is null"))?;
        Ok(InstanceInput {
            reference: String::new(),
            part: Some(part),
            position,
            name: String::new(),
            value: String::new(),
            angle: 0.0,
            mirror: false,
            gate: gate.to_owned(),
            technology: String::new(),
        })
    }

    /// `Instances.add(input)` on sheet `sheet` (§8.4): adds the part (component input)
    /// or places another gate of an existing part (gate input), with its pins.
    /// Nothing changes on failure.
    pub fn add_instance(
        &mut self,
        sheet: SheetId,
        input: &InstanceInput,
        source: &impl PartSource,
    ) -> Result<InstanceId, EcadError> {
        let owner = self
            .sheet(sheet)
            .ok_or_else(|| EcadError::caller("the collection is not of a sheet of this schematic"))?
            .owner;
        if !is_schematic_angle(input.angle) {
            return Err(EcadError::caller(format!(
                "the angle {} is not one of 0, 90, 180, 270",
                input.angle
            )));
        }
        check_point(input.position)?;

        if let Some(part_id) = input.part {
            if !input.name.is_empty() || !input.value.is_empty() || !input.technology.is_empty() {
                return Err(EcadError::caller(
                    "a gate input takes no name, value or technology",
                ));
            }
            let part = self.part(part_id).ok_or_else(|| no_object("part"))?;
            let gate = part
                .definition
                .gates
                .iter()
                .find(|g| g.name.eq_ignore_ascii_case(&input.gate))
                .ok_or_else(|| {
                    EcadError::caller(format!("the device has no gate {:?}", input.gate))
                })?
                .clone();
            if self
                .instances
                .iter()
                .any(|i| i.part == part_id && i.gate.eq_ignore_ascii_case(&gate.name))
            {
                return Err(EcadError::caller(format!(
                    "gate {} of part {} is already placed",
                    gate.name, part.name
                )));
            }
            if self.part_scope(part_id) != Some(owner) {
                return Err(EcadError::caller(
                    "a gate must be placed in the scope (schematic or module) of its part",
                ));
            }
            return Ok(self.place(part_id, &gate, sheet, input));
        }

        let definition = source.resolve(&input.reference)?;
        let gate = if input.gate.is_empty() {
            default_gate(&definition.gates)
                .ok_or_else(|| EcadError::caller("the device has no gate to place"))?
                .clone()
        } else {
            definition
                .gates
                .iter()
                .find(|g| g.name.eq_ignore_ascii_case(&input.gate))
                .ok_or_else(|| {
                    EcadError::caller(format!("the device has no gate {:?}", input.gate))
                })?
                .clone()
        };
        let technology = if input.technology.is_empty() {
            definition.technology.clone()
        } else {
            let t = definition
                .technologies
                .iter()
                .find(|t| t.name.eq_ignore_ascii_case(&input.technology))
                .ok_or_else(|| {
                    EcadError::caller(format!(
                        "the device has no technology {:?}",
                        input.technology
                    ))
                })?;
            store_upper(&t.name)
        };
        let name = if input.name.is_empty() {
            self.next_free_part_name(owner, &definition.prefix)
        } else {
            validate_part_name(&input.name)?;
            if self.name_taken(owner, &input.name, None, None) {
                return Err(EcadError::caller(format!(
                    "the name {:?} is already in use",
                    input.name
                )));
            }
            store_upper(&input.name)
        };
        let value = if input.value.is_empty() {
            definition.value.clone()
        } else {
            if !definition.user_value && input.value != definition.value {
                return Err(EcadError::caller(
                    "the device set has no user-definable value",
                ));
            }
            input.value.clone()
        };
        let part = Part {
            id: PartId::fresh(),
            name,
            value,
            technology,
            definition,
            variants: Vec::new(),
        };
        let part_id = part.id;
        self.parts.push(part);
        Ok(self.place(part_id, &gate, sheet, input))
    }

    /// Places gate `gate` of `part` (validated) with its pins.
    fn place(
        &mut self,
        part: PartId,
        gate: &GateSpec,
        sheet: SheetId,
        input: &InstanceInput,
    ) -> InstanceId {
        let inst = Instance {
            id: InstanceId::fresh(),
            part,
            gate: gate.name.clone(),
            sheet,
            x: input.position.x(),
            y: input.position.y(),
            angle: input.angle,
            mirror: input.mirror,
        };
        let id = inst.id;
        self.instances.push(inst);
        for spec in &gate.pins {
            self.pins.push(InstancePin {
                id: PinId::fresh(),
                instance: id,
                spec: spec.clone(),
            });
        }
        id
    }

    /// `Instances.addByRef(reference, position)`: `add` with every default.
    pub fn add_instance_by_ref(
        &mut self,
        sheet: SheetId,
        reference: &str,
        position: EcadPoint2D,
        source: &impl PartSource,
    ) -> Result<InstanceId, EcadError> {
        let input = self.create_input(Some(reference), position)?;
        self.add_instance(sheet, &input, source)
    }

    /// The next free `<PREFIX><n>` (n from 1) in scope `owner`; an empty prefix uses
    /// `U$`.
    fn next_free_part_name(&self, owner: Option<ModuleId>, prefix: &str) -> String {
        let base = if prefix.is_empty() {
            "U$".to_owned()
        } else {
            store_upper(prefix)
        };
        (1u64..)
            .map(|n| format!("{base}{n}"))
            .find(|c| !self.name_taken(owner, c, None, None))
            .unwrap_or_default()
    }

    /// `Instance.deleteMe` (§8.4): its net connections go (nets and wires stay); the
    /// last instance of a part takes the part with it. Refused when the gate has add
    /// level Must while other gates of the part are placed.
    pub fn delete_instance(&mut self, id: InstanceId) -> Result<(), EcadError> {
        let inst = self.instance(id).ok_or_else(|| no_object("instance"))?;
        let part = self.part(inst.part).ok_or_else(|| no_object("part"))?;
        let others = self
            .instances
            .iter()
            .filter(|i| i.part == inst.part && i.id != id)
            .count();
        if others > 0 && part.gate_add_level(&inst.gate) == Some(GateAddLevels::MustGateAddLevel) {
            return Err(EcadError::caller(format!(
                "gate {} of part {} must stay placed while other gates are placed",
                inst.gate, part.name
            )));
        }
        self.remove_instance_objects(id);
        self.remove_parts_without_instances();
        Ok(())
    }

    /// Removes an instance, its pins and every net reference to them.
    fn remove_instance_objects(&mut self, id: InstanceId) {
        let pins: Vec<PinId> = self
            .pins
            .iter()
            .filter(|p| p.instance == id)
            .map(|p| p.id)
            .collect();
        self.detach_pins(&pins);
        self.pins.retain(|p| p.instance != id);
        if let Some(p) = pos_of(&self.instances, id) {
            self.instances.remove(p);
        }
    }
}

/// Validates a part / instance / module-instance name (§2.4).
pub(crate) fn validate_part_name(name: &str) -> Result<(), EcadError> {
    if name.is_empty() {
        return Err(EcadError::caller("the name must not be empty"));
    }
    if !part_instance_module_instance_name_ok(name) {
        return Err(EcadError::caller(format!(
            "the name {name:?} must not contain a space, ';', ':' or '&'"
        )));
    }
    Ok(())
}

/// The §8.4 gate default: first gate with add level Next, else the first Must or
/// Always gate, else the first gate.
fn default_gate(gates: &[GateSpec]) -> Option<&GateSpec> {
    gates
        .iter()
        .find(|g| g.add_level == GateAddLevels::NextGateAddLevel)
        .or_else(|| {
            gates.iter().find(|g| {
                matches!(
                    g.add_level,
                    GateAddLevels::MustGateAddLevel | GateAddLevels::AlwaysGateAddLevel
                )
            })
        })
        .or_else(|| gates.first())
}

/// Refuses a point outside ±640 000 000.
pub(crate) fn check_point(p: EcadPoint2D) -> Result<(), EcadError> {
    if !coord_ok(p.x()) || !coord_ok(p.y()) {
        return Err(EcadError::caller(format!(
            "the point ({}, {}) is outside the ±640000000 range",
            p.x(),
            p.y()
        )));
    }
    Ok(())
}

/// The error for an id that names no object of the expected kind.
pub(crate) fn no_object(kind: &str) -> EcadError {
    EcadError::caller(format!("the {kind} does not exist in this schematic"))
}

#[cfg(test)]
pub(crate) mod fixtures {
    use super::*;

    /// A pin spec at `(x, y)` pointing `outward`, with one pad.
    pub fn pin(name: &str, x: i32, y: i32, outward: i32, pad: &str) -> PinSpec {
        PinSpec {
            name: name.to_owned(),
            x,
            y,
            outward,
            pad_numbers: vec![pad.to_owned()],
            direction: PinDirections::PasPinDirection,
            length: PinLengths::PointPinLength,
        }
    }

    /// A fixture library:
    /// - `R`: resistor, prefix R, one gate G with pins 1 (−0.2 in, 0) and 2 (+0.2 in, 0);
    /// - `QUAD`: four-gate device, prefix IC, gates A (Next), B (Next), P (Must,
    ///   supply pins), with technologies "", "LS" (value 74LS00) and "HC";
    /// - `NOPKG`: no package, no user value, prefix X;
    /// - `NC`: one gate with an NC-direction pin.
    #[derive(Debug)]
    pub struct Lib;

    impl PartSource for Lib {
        fn resolve(&self, reference: &str) -> Result<PartDefinition, EcadError> {
            let two_pin = |name: &str| GateSpec {
                name: name.to_owned(),
                add_level: GateAddLevels::NextGateAddLevel,
                frames: Vec::new(),
                pins: vec![
                    pin("1", -1_625_600, 0, 180, "1"),
                    pin("2", 1_625_600, 0, 0, "2"),
                ],
            };
            match reference {
                "R" => Ok(PartDefinition {
                    library: "rcl".into(),
                    device_set: "R".into(),
                    device: "0805".into(),
                    prefix: "R".into(),
                    value: "10k".into(),
                    user_value: true,
                    technology: String::new(),
                    technologies: vec![TechnologySpec {
                        name: String::new(),
                        value: None,
                    }],
                    package: "0805".into(),
                    gates: vec![two_pin("G$1")],
                }),
                "QUAD" => Ok(PartDefinition {
                    library: "logic".into(),
                    device_set: "7400".into(),
                    device: "N".into(),
                    prefix: "IC".into(),
                    value: "7400".into(),
                    user_value: false,
                    technology: String::new(),
                    technologies: vec![
                        TechnologySpec {
                            name: String::new(),
                            value: None,
                        },
                        TechnologySpec {
                            name: "LS".into(),
                            value: Some("74LS00".into()),
                        },
                        TechnologySpec {
                            name: "HC".into(),
                            value: None,
                        },
                    ],
                    package: "DIL14".into(),
                    gates: vec![
                        two_pin("A"),
                        two_pin("B"),
                        GateSpec {
                            name: "P".into(),
                            add_level: GateAddLevels::MustGateAddLevel,
                            frames: Vec::new(),
                            pins: vec![pin("VCC", 0, 812_800, 90, "14")],
                        },
                    ],
                }),
                "NOPKG" => Ok(PartDefinition {
                    library: "misc".into(),
                    device_set: "FRAME".into(),
                    device: String::new(),
                    prefix: "X".into(),
                    value: "FRAME".into(),
                    user_value: false,
                    technology: String::new(),
                    technologies: vec![],
                    package: String::new(),
                    gates: vec![two_pin("G$1")],
                }),
                "GND" => Ok(PartDefinition {
                    library: "supply".into(),
                    device_set: "GND".into(),
                    device: String::new(),
                    prefix: "SUPPLY".into(),
                    value: "GND".into(),
                    user_value: false,
                    technology: String::new(),
                    technologies: vec![],
                    package: String::new(),
                    gates: vec![GateSpec {
                        name: "G$1".into(),
                        add_level: GateAddLevels::NextGateAddLevel,
                        frames: Vec::new(),
                        pins: vec![PinSpec {
                            direction: PinDirections::SupPinDirection,
                            ..pin("GND", 0, 0, 90, "")
                        }],
                    }],
                }),
                "REQ" => Ok(PartDefinition {
                    library: "misc".into(),
                    device_set: "OPAMP".into(),
                    device: "D".into(),
                    prefix: "".into(),
                    value: "OPAMP".into(),
                    user_value: true,
                    technology: String::new(),
                    technologies: vec![],
                    package: "SO8".into(),
                    gates: vec![
                        two_pin("A"),
                        GateSpec {
                            name: "PWR".into(),
                            add_level: GateAddLevels::RequestGateAddLevel,
                            frames: Vec::new(),
                            pins: vec![pin("V+", 0, 812_800, 90, "8")],
                        },
                    ],
                }),
                "NC" => Ok(PartDefinition {
                    library: "misc".into(),
                    device_set: "NCDEV".into(),
                    device: String::new(),
                    prefix: "U".into(),
                    value: "NC".into(),
                    user_value: true,
                    technology: String::new(),
                    technologies: vec![],
                    package: "SOT".into(),
                    gates: vec![GateSpec {
                        name: "G$1".into(),
                        add_level: GateAddLevels::NextGateAddLevel,
                        frames: Vec::new(),
                        pins: vec![PinSpec {
                            direction: PinDirections::NCPinDirection,
                            ..pin("NC", 0, 0, 0, "1")
                        }],
                    }],
                }),
                _ => Err(EcadError::caller(format!(
                    "unknown reference {reference:?}"
                ))),
            }
        }
    }

    /// Places `reference` at `(x, y)` on `sheet` with every default.
    pub fn place(
        sch: &mut Schematic,
        sheet: SheetId,
        reference: &str,
        x: i32,
        y: i32,
    ) -> InstanceId {
        sch.add_instance_by_ref(sheet, reference, EcadPoint2D::create(x, y), &Lib)
            .expect("placement succeeds")
    }
}

#[cfg(test)]
mod tests {
    use super::fixtures::{Lib, place};
    use super::*;

    fn first_sheet(sch: &Schematic) -> SheetId {
        sch.sheets()[0].id()
    }

    #[test]
    fn new_schematic_defaults() {
        let sch = Schematic::new("a.sch");
        assert_eq!(sch.sheets().len(), 1);
        assert_eq!(sch.xref_label(), "%F%N/%S.%C%R");
        assert_eq!(sch.xref_part(), "/%S.%C%R");
        assert_eq!(sch.sheet_limit(), 999);
        assert_eq!(sch.vertical_text(), VerticalTextModes::UpVerticalTextMode);
    }

    #[test]
    fn sheets_number_and_renumber() {
        let mut sch = Schematic::new("a.sch");
        let s1 = first_sheet(&sch);
        let s2 = sch.add_sheet("two", "").unwrap();
        let s3 = sch.add_sheet("two", "dup names allowed").unwrap();
        assert_eq!(sch.sheet_number(s3), Some(3));
        assert_eq!(sch.sheet_by_name("two").unwrap().id(), s2);
        assert!(sch.sheet_by_name("TWO").is_none(), "sheet lookup is exact");
        sch.delete_sheet(s2).unwrap();
        assert_eq!(sch.sheet_number(s3), Some(2));
        assert_eq!(sch.sheet_number(s1), Some(1));
        sch.delete_sheet(s3).unwrap();
        assert!(sch.delete_sheet(s1).is_err(), "the only sheet stays");
    }

    #[test]
    fn sheet_limit_counts_every_sheet() {
        let mut sch = Schematic::new("a.sch");
        sch.sheet_limit = 2;
        sch.add_sheet("", "").unwrap();
        assert!(sch.add_sheet("", "").is_err());
        assert_eq!(sch.sheets().len(), 2);
    }

    #[test]
    fn open_sheet_is_not_deleted() {
        let mut sch = Schematic::new("a.sch");
        let s2 = sch.add_sheet("", "").unwrap();
        sch.set_sheet_open_in_editor(s2, true).unwrap();
        assert!(sch.delete_sheet(s2).is_err());
        assert_eq!(sch.sheets().len(), 2);
    }

    #[test]
    fn add_instance_defaults_names_and_pins() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 3_251_200, 0);
        let p1 = sch.instance(r1).unwrap().part();
        assert_eq!(sch.part(p1).unwrap().name(), "R1");
        assert_eq!(sch.instance_name(r2).as_deref(), Some("R2"));
        assert_eq!(sch.part(p1).unwrap().value(), "10k");
        let pins = sch.instance_pins(r2);
        assert_eq!(pins.len(), 2);
        assert_eq!(
            sch.pin_position(pins[0].id()),
            Some(EcadPoint2D::create(1_625_600, 0))
        );
    }

    #[test]
    fn pin_positions_follow_rotation_and_mirror() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let mut input = sch
            .create_input(Some("R"), EcadPoint2D::create(1000, 2000))
            .unwrap();
        input.angle = 90.0;
        let r = sch.add_instance(s, &input, &Lib).unwrap();
        let pin2 = sch.instance_pin_by_name(r, "2").unwrap().id();
        // (+1 625 600, 0) rotated 90° CCW is (0, +1 625 600).
        assert_eq!(
            sch.pin_position(pin2),
            Some(EcadPoint2D::create(1000, 2000 + 1_625_600))
        );
        assert_eq!(sch.pin_outward(pin2), Some(90));
        sch.set_instance_angle(r, 0.0).unwrap();
        sch.set_instance_mirror(r, true).unwrap();
        // Mirroring negates X: pin 2 moves to the left and faces left.
        assert_eq!(
            sch.pin_position(pin2),
            Some(EcadPoint2D::create(1000 - 1_625_600, 2000))
        );
        assert_eq!(sch.pin_outward(pin2), Some(180));
        assert!(sch.set_instance_angle(r, 45.0).is_err());
    }

    #[test]
    fn explicit_names_are_validated_and_unique() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let mut input = sch
            .create_input(Some("R"), EcadPoint2D::create(0, 0))
            .unwrap();
        input.name = "rx".into();
        let r = sch.add_instance(s, &input, &Lib).unwrap();
        assert_eq!(sch.instance_name(r).as_deref(), Some("RX"));
        input.name = "Rx".into();
        assert!(
            sch.add_instance(s, &input, &Lib).is_err(),
            "case-insensitive clash"
        );
        input.name = "A:B".into();
        assert!(sch.add_instance(s, &input, &Lib).is_err());
        input.name = "A B".into();
        assert!(sch.add_instance(s, &input, &Lib).is_err());
        assert_eq!(sch.parts().len(), 1, "failed adds change nothing");
    }

    #[test]
    fn gate_defaults_and_gate_inputs() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let a = place(&mut sch, s, "QUAD", 0, 0);
        let part = sch.instance(a).unwrap().part();
        assert_eq!(sch.instance(a).unwrap().gate(), "A");
        assert_eq!(sch.instance_name(a).as_deref(), Some("IC1A"));
        let gi = sch
            .create_gate_input(Some(part), Some("B"), EcadPoint2D::create(0, 4_000_000))
            .unwrap();
        let b = sch.add_instance(s, &gi, &Lib).unwrap();
        assert_eq!(sch.instance(b).unwrap().part(), part);
        assert!(
            sch.add_instance(s, &gi, &Lib).is_err(),
            "gate B already placed"
        );
        let mut named = gi.clone();
        named.gate = "P".into();
        named.name = "X".into();
        assert!(
            sch.add_instance(s, &named, &Lib).is_err(),
            "gate input takes no name"
        );
        let mut missing = gi;
        missing.gate = "Z".into();
        assert!(sch.add_instance(s, &missing, &Lib).is_err());
        assert!(
            sch.create_gate_input(None, Some("A"), EcadPoint2D::default())
                .is_err()
        );
    }

    #[test]
    fn instance_input_refusals_change_nothing() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let mut input = sch
            .create_input(Some("R"), EcadPoint2D::create(0, 0))
            .unwrap();
        input.angle = 30.0;
        assert!(sch.add_instance(s, &input, &Lib).is_err());
        input.angle = 0.0;
        input.position = EcadPoint2D::create(640_000_001, 0);
        assert!(sch.add_instance(s, &input, &Lib).is_err());
        input.position = EcadPoint2D::create(0, 0);
        input.reference = "NOPE".into();
        assert!(sch.add_instance(s, &input, &Lib).is_err());
        let mut quad = sch
            .create_input(Some("QUAD"), EcadPoint2D::create(0, 0))
            .unwrap();
        quad.value = "custom".into();
        assert!(sch.add_instance(s, &quad, &Lib).is_err(), "no user value");
        quad.value.clear();
        quad.technology = "xx".into();
        assert!(
            sch.add_instance(s, &quad, &Lib).is_err(),
            "unknown technology"
        );
        assert!(sch.parts().is_empty() && sch.instances().is_empty() && sch.pins.is_empty());
        assert!(sch.create_input(None, EcadPoint2D::default()).is_err());
    }

    #[test]
    fn instance_pins_item_errors_out_of_range() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let r = place(&mut sch, s, "R", 0, 0);
        assert!(sch.instance_pin_item(r, 1).is_ok());
        assert!(sch.instance_pin_item(r, 2).is_err());
        assert_eq!(sch.instance_pin_by_number(r, "2").unwrap().name(), "2");
        assert!(sch.instance_pin_by_number(r, "3").is_none());
    }

    #[test]
    fn must_gate_delete_rules() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let a = place(&mut sch, s, "QUAD", 0, 0);
        let part = sch.instance(a).unwrap().part();
        let gi = sch
            .create_gate_input(Some(part), Some("P"), EcadPoint2D::create(0, 4_000_000))
            .unwrap();
        let p = sch.add_instance(s, &gi, &Lib).unwrap();
        assert!(
            sch.delete_instance(p).is_err(),
            "Must gate while A is placed"
        );
        sch.delete_instance(a).unwrap();
        // P is now the last instance: deleting it takes the part.
        sch.delete_instance(p).unwrap();
        assert!(sch.part(part).is_none());
        assert!(sch.pins.is_empty());
    }

    #[test]
    fn deleting_a_sheet_keeps_other_sheets_intact() {
        let mut sch = Schematic::new("a.sch");
        let s1 = first_sheet(&sch);
        let s2 = sch.add_sheet("", "").unwrap();
        let a = place(&mut sch, s1, "QUAD", 0, 0);
        let part = sch.instance(a).unwrap().part();
        let gi = sch
            .create_gate_input(Some(part), Some("B"), EcadPoint2D::create(0, 0))
            .unwrap();
        let b = sch.add_instance(s2, &gi, &Lib).unwrap();
        let r = place(&mut sch, s2, "R", 9_000_000, 0);
        sch.push_error(Error {
            sheet: 2,
            ..Error::default()
        });
        sch.push_error(Error {
            sheet: 1,
            ..Error::default()
        });
        sch.delete_sheet(s1).unwrap();
        // The part keeps its gate on sheet 2; R is untouched; sheet 2 became 1.
        assert!(sch.instance(a).is_none());
        assert_eq!(sch.instance(b).unwrap().part(), part);
        assert!(sch.part(part).is_some());
        assert_eq!(sch.instance_pins(r).len(), 2);
        assert_eq!(sch.sheet_number(s2), Some(1));
        assert_eq!(sch.errors().len(), 1);
        assert_eq!(sch.errors()[0].sheet, 1);
    }

    #[test]
    fn must_gate_blocks_sheet_delete() {
        let mut sch = Schematic::new("a.sch");
        let s1 = first_sheet(&sch);
        let s2 = sch.add_sheet("", "").unwrap();
        let a = place(&mut sch, s1, "QUAD", 0, 0);
        let part = sch.instance(a).unwrap().part();
        let gi = sch
            .create_gate_input(Some(part), Some("P"), EcadPoint2D::create(0, 0))
            .unwrap();
        sch.add_instance(s2, &gi, &Lib).unwrap();
        assert!(sch.delete_sheet(s2).is_err());
        sch.linked = true;
        // On a linked board any gate of a part spread over sheets refuses.
        assert!(sch.delete_sheet(s1).is_err());
    }

    #[test]
    fn delete_part_and_rename() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 0, 4_000_000);
        let p1 = sch.instance(r1).unwrap().part();
        let p2 = sch.instance(r2).unwrap().part();
        assert!(sch.set_part_name(p2, "r1").is_err());
        sch.set_instance_name(r2, "load").unwrap();
        assert_eq!(sch.part(p2).unwrap().name(), "LOAD");
        assert!(sch.part_by_name("load").is_some());
        sch.delete_part(p1).unwrap();
        assert!(sch.instance(r1).is_none());
        assert_eq!(sch.instance_pins(r2).len(), 2);
        assert_eq!(sch.parts().len(), 1);
    }

    #[test]
    fn part_value_respects_user_value() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let q = place(&mut sch, s, "QUAD", 0, 0);
        let r = place(&mut sch, s, "R", 0, 4_000_000);
        assert!(sch.set_instance_value(q, "other").is_err());
        sch.set_instance_value(r, "4k7").unwrap();
        assert_eq!(sch.instance_value(r), Some("4k7"));
    }

    #[test]
    fn generated_part_names() {
        let mut sch = Schematic::new("a.sch");
        assert_eq!(
            sch.next_free_part_name(None, "u2"),
            "U21",
            "no separator for parts"
        );
        assert_eq!(sch.next_free_part_name(None, ""), "U$1");
        let s = first_sheet(&sch);
        place(&mut sch, s, "R", 0, 0);
        assert_eq!(sch.next_free_part_name(None, "R"), "R2");
    }

    #[test]
    fn request_gates_always_carry_their_gate_name() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let a = place(&mut sch, s, "REQ", 0, 0);
        assert_eq!(
            sch.instance_name(a).as_deref(),
            Some("U$1"),
            "one counted gate"
        );
        let part = sch.instance(a).unwrap().part();
        let gi = sch
            .create_gate_input(Some(part), Some("PWR"), EcadPoint2D::create(0, 4_000_000))
            .unwrap();
        let p = sch.add_instance(s, &gi, &Lib).unwrap();
        assert_eq!(sch.instance_name(p).as_deref(), Some("U$1PWR"));
    }

    #[test]
    fn supply_parts_cannot_be_renamed() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let g = place(&mut sch, s, "GND", 0, 0);
        let part = sch.instance(g).unwrap().part();
        assert!(sch.part(part).unwrap().is_supply());
        assert_eq!(sch.part(part).unwrap().name(), "SUPPLY1");
        assert!(sch.set_part_name(part, "X").is_err());
    }

    #[test]
    fn technologies_are_stored_upper_case() {
        let mut sch = Schematic::new("a.sch");
        let s = first_sheet(&sch);
        let mut input = sch
            .create_input(Some("QUAD"), EcadPoint2D::create(0, 0))
            .unwrap();
        input.technology = "ls".into();
        let i = sch.add_instance(s, &input, &Lib).unwrap();
        let part = sch.instance(i).unwrap().part();
        assert_eq!(sch.part(part).unwrap().technology(), "LS");
    }
}
