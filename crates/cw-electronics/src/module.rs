//! Modules, ports and module instances (§10).
//!
//! A [`Module`] is a reusable block of schematic with its own sheets (held in the
//! schematic's sheet table with the module as owner), ports, parts, bus definitions and
//! variant definitions. A [`ModuleInstance`] places it on a sheet as a `dx` × `dy` box;
//! every [`Port`] of the module appears on every instance as a [`PortInstance`] whose
//! line reaches 200 mil outside the border. Nets connect to a port instance at the tip
//! of that line ([`Nets.addByPath`](crate::schematic::Schematic::add_by_path)).
//!
//! A port instance is that port drawn on one instance: its side and coordinate are the
//! port's, so changing them through either the port or any of its instances moves
//! every instance's tip, and so does resizing the module or moving, rotating or
//! mirroring the instance. Wire ends lying on a tip move with it ("wires follow").
//!
//! Sheet coordinates of a module-local point: mirror about the vertical axis through
//! the center (X negated), rotate counter-clockwise by the instance angle, then add the
//! center.

use crate::bus::{BusMember, BusSpec};
use crate::enums::{PortBorderSides, PortDirections};
use crate::error::EcadError;
use crate::ids::{
    BusId, ModuleId, ModuleInstanceId, NetId, PartId, PinId, PortId, PortInstanceId, SheetId,
    VariantDefId,
};
use crate::names::{module_name_ok, store_upper, strip_module_suffix};
use crate::net::SegmentOwner;
use crate::schematic::{
    Schematic, Sheet, check_point, find, find_mut, keyed, no_object, rotate_mirror,
    validate_part_name,
};
use crate::units::{EcadPoint2D, MIL_800_U, MIL_1200_U, PORT_LINE_U, RADIUS_LIMIT_U};

/// The default module width: 1200 mil.
pub const DEFAULT_MODULE_DX: i32 = MIL_1200_U;

/// The default module height: 800 mil.
pub const DEFAULT_MODULE_DY: i32 = MIL_800_U;

/// True when a module width or height lies within 0..=320 000 000.
#[must_use]
pub fn module_size_ok(v: i32) -> bool {
    (0..=RADIUS_LIMIT_U).contains(&v)
}

// ---------------------------------------------------------------- objects --

/// A module (§10.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Module {
    pub(crate) id: ModuleId,
    pub(crate) name: String,
    pub(crate) prefix: String,
    pub(crate) dx: i32,
    pub(crate) dy: i32,
    pub(crate) description: String,
}

impl Module {
    /// The module's id.
    #[must_use]
    pub fn id(&self) -> ModuleId {
        self.id
    }

    /// The name (stored upper case).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The instance-name prefix; `""` uses the module name.
    #[must_use]
    pub fn prefix(&self) -> &str {
        &self.prefix
    }

    /// Width.
    #[must_use]
    pub fn dx(&self) -> i32 {
        self.dx
    }

    /// Height.
    #[must_use]
    pub fn dy(&self) -> i32 {
        self.dy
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
}

/// A module port (§10.3).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Port {
    pub(crate) id: PortId,
    pub(crate) module: ModuleId,
    pub(crate) name: String,
    pub(crate) direction: PortDirections,
    pub(crate) side: PortBorderSides,
    pub(crate) coord: i32,
}

impl Port {
    /// The port's id.
    #[must_use]
    pub fn id(&self) -> PortId {
        self.id
    }

    /// `Port.module`.
    #[must_use]
    pub fn module(&self) -> ModuleId {
        self.module
    }

    /// The name: a net name or a bus specification, upper case.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The direction.
    #[must_use]
    pub fn direction(&self) -> PortDirections {
        self.direction
    }

    /// The border side.
    #[must_use]
    pub fn side(&self) -> PortBorderSides {
        self.side
    }

    /// The position along the side: +X on top/bottom, +Y on left/right.
    #[must_use]
    pub fn coord(&self) -> i32 {
        self.coord
    }

    /// `Port.isBus`: the name stands for more than one net (`D[3]` and `A` are not
    /// buses, `A,B` and `D[0..1]` are).
    #[must_use]
    pub fn is_bus(&self) -> bool {
        port_name_is_bus_spec(&self.name)
            && BusSpec::parse(&self.name).is_ok_and(|s| s.is_multi_net())
    }
}

/// One entry of a port's net mapping: how a bus inside the module meets a bus on the
/// parent sheet.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PortNetMappingEntry {
    /// The bus specification inside the module (`D[0..3]`).
    pub internal_bus_spec: String,
    /// The bus specification on the parent sheet (`A[0..3]`).
    pub external_bus_spec: String,
}

/// A port drawn on one module instance (§10.3).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PortInstance {
    pub(crate) id: PortInstanceId,
    pub(crate) module_instance: ModuleInstanceId,
    pub(crate) port: PortId,
    pub(crate) connected_bus: Option<BusId>,
}

impl PortInstance {
    /// The port instance's id.
    #[must_use]
    pub fn id(&self) -> PortInstanceId {
        self.id
    }

    /// `PortInstance.moduleInst`.
    #[must_use]
    pub fn module_instance(&self) -> ModuleInstanceId {
        self.module_instance
    }

    /// `PortInstance.port`.
    #[must_use]
    pub fn port(&self) -> PortId {
        self.port
    }

    /// `PortInstance.connectedBus`: the parent-sheet bus attached to a bus port.
    #[must_use]
    pub fn connected_bus(&self) -> Option<BusId> {
        self.connected_bus
    }
}

/// A placed module (§10.2).
#[derive(Clone, Debug, PartialEq)]
pub struct ModuleInstance {
    pub(crate) id: ModuleInstanceId,
    pub(crate) module: ModuleId,
    pub(crate) sheet: SheetId,
    pub(crate) name: String,
    pub(crate) x: i32,
    pub(crate) y: i32,
    pub(crate) angle: f64,
    pub(crate) mirror: bool,
    pub(crate) offset: i32,
    pub(crate) module_variant: Option<VariantDefId>,
    pub(crate) locked: bool,
}

impl ModuleInstance {
    /// The instance's id.
    #[must_use]
    pub fn id(&self) -> ModuleInstanceId {
        self.id
    }

    /// The placed module.
    #[must_use]
    pub fn module(&self) -> ModuleId {
        self.module
    }

    /// The sheet holding the instance.
    #[must_use]
    pub fn sheet(&self) -> SheetId {
        self.sheet
    }

    /// The name (upper case).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Center X.
    #[must_use]
    pub fn x(&self) -> i32 {
        self.x
    }

    /// Center Y.
    #[must_use]
    pub fn y(&self) -> i32 {
        self.y
    }

    /// `ModuleInstance.center`.
    #[must_use]
    pub fn center(&self) -> EcadPoint2D {
        EcadPoint2D::create(self.x, self.y)
    }

    /// Rotation: 0, 90, 180 or 270.
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// Mirrored about the vertical axis through the center.
    #[must_use]
    pub fn mirror(&self) -> bool {
        self.mirror
    }

    /// The part-name offset: 0 or a positive multiple of 100.
    #[must_use]
    pub fn offset(&self) -> i32 {
        self.offset
    }

    /// The module variant used; `None` = the module's base variant.
    #[must_use]
    pub fn module_variant(&self) -> Option<VariantDefId> {
        self.module_variant
    }

    /// Locked.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }

    /// Maps a module-local point to sheet coordinates.
    #[must_use]
    pub fn transform(&self, x: i32, y: i32) -> EcadPoint2D {
        let (rx, ry) = rotate_mirror(x, y, self.angle, self.mirror);
        EcadPoint2D::create(self.x.saturating_add(rx), self.y.saturating_add(ry))
    }
}

keyed!(
    Module => ModuleId,
    Port => PortId,
    PortInstance => PortInstanceId,
    ModuleInstance => ModuleInstanceId,
);

// --------------------------------------------------------------- geometry --

/// The length of a side: top/bottom span `dx`, left/right span `dy`.
fn side_length(side: PortBorderSides, dx: i32, dy: i32) -> i32 {
    match side {
        PortBorderSides::TopBorderSide | PortBorderSides::BottomBorderSide => dx,
        PortBorderSides::LeftBorderSide | PortBorderSides::RightBorderSide => dy,
    }
}

/// Whether `coord` lies within −len/2..=len/2 of `side`.
fn coord_in_side(coord: i32, side: PortBorderSides, dx: i32, dy: i32) -> bool {
    let half = side_length(side, dx, dy) / 2;
    (-half..=half).contains(&coord)
}

/// Scales a coordinate by `new_len / old_len`, rounded to the nearest unit (halves
/// away from zero); a zero-length old side gives 0.
fn scaled_coord(coord: i32, old_len: i32, new_len: i32) -> i32 {
    if old_len == 0 {
        return 0;
    }
    let num = i64::from(coord) * i64::from(new_len);
    let den = i64::from(old_len);
    let q = if num >= 0 {
        (num + den / 2) / den
    } else {
        (num - den / 2) / den
    };
    i32::try_from(q).unwrap_or(0)
}

/// The tip of a port line in module-local coordinates: on the border plus 200 mil
/// outwards.
#[must_use]
pub fn port_tip(side: PortBorderSides, coord: i32, dx: i32, dy: i32) -> (i32, i32) {
    match side {
        PortBorderSides::TopBorderSide => (coord, dy / 2 + PORT_LINE_U),
        PortBorderSides::BottomBorderSide => (coord, -(dy / 2) - PORT_LINE_U),
        PortBorderSides::RightBorderSide => (dx / 2 + PORT_LINE_U, coord),
        PortBorderSides::LeftBorderSide => (-(dx / 2) - PORT_LINE_U, coord),
    }
}

/// True when a port name is read as a bus specification: it holds `[`, `]` or `,`.
fn port_name_is_bus_spec(name: &str) -> bool {
    name.contains(['[', ']', ','])
}

/// The net names a port name stands for: the members of a bus specification, or
/// the name itself.
fn port_nets(name: &str) -> Vec<String> {
    if port_name_is_bus_spec(name) {
        BusSpec::parse(name).map(|s| s.nets()).unwrap_or_default()
    } else {
        vec![name.to_owned()]
    }
}

/// The §10.3 name conflict between a new port name and another port's name: the
/// same name, a net of one inside the other's bus, or overlapping bus members.
fn port_names_conflict(new: &str, other: &str) -> bool {
    if new.eq_ignore_ascii_case(other) {
        return true;
    }
    let a = port_nets(new);
    let b = port_nets(other);
    a.iter()
        .any(|n| b.iter().any(|m| n.eq_ignore_ascii_case(m)))
}

/// Validates a port name (§10.3): empty fails with `name.empty`; a space, `;` and
/// `:` (looked for in that order) and then control characters fail with
/// `name.forbidden_char`; a name holding `[`, `]` or `,` must parse as a bus
/// specification (`port_bus_invalid`) and returns it, any other name is a plain net
/// name (`None`).
fn validate_port_name(name: &str) -> Result<Option<BusSpec>, EcadError> {
    if name.is_empty() {
        return Err(EcadError::caller_kind(
            "name.empty",
            "the port name must not be empty",
        ));
    }
    crate::net::check_name_chars(name, "port")?;
    if !port_name_is_bus_spec(name) {
        return Ok(None);
    }
    BusSpec::parse(name).map(Some).map_err(|e| {
        EcadError::caller_kind(
            "port_bus_invalid",
            format!("the port name {name:?} is not a valid bus: {}", e.text()),
        )
    })
}

impl Schematic {
    // ------------------------------------------------------------- modules --

    /// `Schematic.modules`.
    #[must_use]
    pub fn modules(&self) -> &[Module] {
        &self.modules
    }

    /// The module with id `id`.
    #[must_use]
    pub fn module(&self, id: ModuleId) -> Option<&Module> {
        find(&self.modules, id)
    }

    /// `Modules.itemByName`: case-insensitive, a trailing `.mod` ignored.
    #[must_use]
    pub fn module_by_name(&self, name: &str) -> Option<&Module> {
        let wanted = strip_module_suffix(name);
        self.modules
            .iter()
            .find(|m| m.name.eq_ignore_ascii_case(wanted))
    }

    /// `Module.sheets`.
    #[must_use]
    pub fn module_sheets(&self, module: ModuleId) -> Vec<&Sheet> {
        self.sheets_of(Some(module))
    }

    /// `Module.parts`.
    #[must_use]
    pub fn module_parts(&self, module: ModuleId) -> Vec<&crate::schematic::Part> {
        self.parts_in_scope(Some(module))
    }

    /// `Module.instances`: where the module is placed.
    #[must_use]
    pub fn module_placements(&self, module: ModuleId) -> Vec<&ModuleInstance> {
        self.module_instances
            .iter()
            .filter(|m| m.module == module)
            .collect()
    }

    /// `Modules.add(name, prefix, dx, dy)` (§10.1): a module with one empty sheet;
    /// `None` sizes take 1200 × 800 mil. Refused for an invalid or used name, an
    /// invalid prefix, a size outside 0..=320 000 000, or no room for its sheet.
    pub fn add_module(
        &mut self,
        name: &str,
        prefix: &str,
        dx: Option<i32>,
        dy: Option<i32>,
    ) -> Result<ModuleId, EcadError> {
        let dx = dx.unwrap_or(DEFAULT_MODULE_DX);
        let dy = dy.unwrap_or(DEFAULT_MODULE_DY);
        if !module_name_ok(name) {
            return Err(EcadError::caller(format!(
                "the module name {name:?} must not be empty or contain a space, ';', ':' or '&'"
            )));
        }
        if self.module_by_name(name).is_some() {
            return Err(EcadError::caller(format!(
                "the module {name:?} already exists"
            )));
        }
        if !prefix.is_empty() && !module_name_ok(prefix) {
            return Err(EcadError::caller(format!(
                "the module prefix {prefix:?} is invalid"
            )));
        }
        if !module_size_ok(dx) || !module_size_ok(dy) {
            return Err(EcadError::caller(format!(
                "the module size {dx} x {dy} is outside 0..{RADIUS_LIMIT_U}"
            )));
        }
        let module = Module {
            id: ModuleId::fresh(),
            name: store_upper(name),
            prefix: store_upper(prefix),
            dx,
            dy,
            description: String::new(),
        };
        let id = module.id;
        self.modules.push(module);
        self.sheets
            .push(Sheet::new(Some(id), String::new(), String::new()));
        Ok(id)
    }

    /// `Module.name` (rw): the same rules as `add`.
    pub fn set_module_name(&mut self, id: ModuleId, name: &str) -> Result<(), EcadError> {
        if self.module(id).is_none() {
            return Err(no_object("module"));
        }
        if !module_name_ok(name) {
            return Err(EcadError::caller(format!(
                "the module name {name:?} is invalid"
            )));
        }
        if self.module_by_name(name).is_some_and(|m| m.id != id) {
            return Err(EcadError::caller(format!(
                "the module {name:?} already exists"
            )));
        }
        if let Some(m) = find_mut(&mut self.modules, id) {
            m.name = store_upper(name);
        }
        Ok(())
    }

    /// `Module.prefix` (rw): `""` uses the module name.
    pub fn set_module_prefix(&mut self, id: ModuleId, prefix: &str) -> Result<(), EcadError> {
        if !prefix.is_empty() && !module_name_ok(prefix) {
            return Err(EcadError::caller(format!(
                "the module prefix {prefix:?} is invalid"
            )));
        }
        let m = find_mut(&mut self.modules, id).ok_or_else(|| no_object("module"))?;
        m.prefix = store_upper(prefix);
        Ok(())
    }

    /// `Module.description` (rw, trimmed).
    pub fn set_module_description(&mut self, id: ModuleId, text: &str) -> Result<(), EcadError> {
        let m = find_mut(&mut self.modules, id).ok_or_else(|| no_object("module"))?;
        m.description = text.trim().to_owned();
        Ok(())
    }

    /// `Module.dx` (rw): within range and at least twice the largest |coord| of the
    /// top and bottom ports; tips move and wires follow.
    pub fn set_module_dx(&mut self, id: ModuleId, dx: i32) -> Result<(), EcadError> {
        self.resize_module(id, Some(dx), None)
    }

    /// `Module.dy` (rw): as [`set_module_dx`](Self::set_module_dx) for left/right.
    pub fn set_module_dy(&mut self, id: ModuleId, dy: i32) -> Result<(), EcadError> {
        self.resize_module(id, None, Some(dy))
    }

    fn resize_module(
        &mut self,
        id: ModuleId,
        dx: Option<i32>,
        dy: Option<i32>,
    ) -> Result<(), EcadError> {
        let m = self.module(id).ok_or_else(|| no_object("module"))?;
        let (ndx, ndy) = (dx.unwrap_or(m.dx), dy.unwrap_or(m.dy));
        if !module_size_ok(ndx) || !module_size_ok(ndy) {
            return Err(EcadError::caller(format!(
                "the module size {ndx} x {ndy} is outside 0..{RADIUS_LIMIT_U}"
            )));
        }
        for p in self.ports.iter().filter(|p| p.module == id) {
            if !coord_in_side(p.coord, p.side, ndx, ndy) {
                return Err(EcadError::caller(format!(
                    "port {} at {} needs the side to be at least {} long",
                    p.name,
                    p.coord,
                    2 * i64::from(p.coord).abs()
                )));
            }
        }
        self.with_tips_following(
            |s| {
                s.module_instances
                    .iter()
                    .filter(|mi| mi.module == id)
                    .map(|mi| mi.id)
                    .collect()
            },
            |s| {
                if let Some(m) = find_mut(&mut s.modules, id) {
                    m.dx = ndx;
                    m.dy = ndy;
                }
            },
        );
        Ok(())
    }

    /// `Module.deleteMe` (§10.1): deletes its sheets with their content, parts,
    /// ports, bus definitions and variants. Refused when the module is placed, a
    /// sheet of it is open in the editor, or an object on its sheets is locked.
    pub fn delete_module(&mut self, id: ModuleId) -> Result<(), EcadError> {
        if self.module(id).is_none() {
            return Err(no_object("module"));
        }
        if self.module_instances.iter().any(|m| m.module == id) {
            return Err(EcadError::caller("the module is placed"));
        }
        let sheets: Vec<SheetId> = self.module_sheets(id).iter().map(|s| s.id()).collect();
        for s in &sheets {
            let sheet = self.sheet(*s).ok_or_else(|| no_object("sheet"))?;
            if sheet.open_in_editor() {
                return Err(EcadError::caller(
                    "a sheet of the module is open in the editor",
                ));
            }
            if self.sheet_has_locked_net_objects(*s) || self.sheet_has_locked_module_instances(*s) {
                return Err(EcadError::caller("an object on a module sheet is locked"));
            }
        }
        for s in &sheets {
            self.purge_sheet_net_objects(*s);
            self.purge_sheet_module_instances(*s);
            let doomed: Vec<_> = self
                .instances
                .iter()
                .filter(|i| i.sheet == *s)
                .map(|i| i.part)
                .collect();
            for part in doomed {
                if self.part(part).is_some() {
                    self.delete_part(part)?;
                }
            }
        }
        self.sheets.retain(|s| s.owner != Some(id));
        self.ports.retain(|p| p.module != id);
        self.bus_definitions.retain(|d| d.owner != Some(id));
        self.variant_defs.retain(|d| d.owner != Some(id));
        self.modules.retain(|m| m.id != id);
        Ok(())
    }

    // ---------------------------------------------------- module instances --

    /// Every placed module instance.
    #[must_use]
    pub fn module_instances(&self) -> &[ModuleInstance] {
        &self.module_instances
    }

    /// The module instance with id `id`.
    #[must_use]
    pub fn module_instance(&self, id: ModuleInstanceId) -> Option<&ModuleInstance> {
        find(&self.module_instances, id)
    }

    /// `Sheet.moduleInstances`.
    #[must_use]
    pub fn sheet_module_instances(&self, sheet: SheetId) -> Vec<&ModuleInstance> {
        self.module_instances
            .iter()
            .filter(|m| m.sheet == sheet)
            .collect()
    }

    pub(crate) fn sheet_has_locked_module_instances(&self, sheet: SheetId) -> bool {
        self.module_instances
            .iter()
            .any(|m| m.sheet == sheet && m.locked)
    }

    /// Removes every module instance of a sheet with its port instances.
    pub(crate) fn purge_sheet_module_instances(&mut self, sheet: SheetId) {
        let doomed: Vec<ModuleInstanceId> = self
            .module_instances
            .iter()
            .filter(|m| m.sheet == sheet)
            .map(|m| m.id)
            .collect();
        for mi in doomed {
            self.remove_module_instance_objects(mi);
        }
    }

    fn remove_module_instance_objects(&mut self, id: ModuleInstanceId) {
        let pis: Vec<PortInstanceId> = self
            .port_instances
            .iter()
            .filter(|p| p.module_instance == id)
            .map(|p| p.id)
            .collect();
        self.detach_ports(&pis);
        self.port_instances.retain(|p| p.module_instance != id);
        self.module_instances.retain(|m| m.id != id);
    }

    /// The modules placed (directly or nested) inside `module`.
    fn nested_modules(&self, module: ModuleId) -> Vec<ModuleId> {
        let mut out = Vec::new();
        let mut stack = vec![module];
        while let Some(m) = stack.pop() {
            for mi in &self.module_instances {
                if self.sheet(mi.sheet).and_then(Sheet::owner) == Some(m)
                    && !out.contains(&mi.module)
                {
                    out.push(mi.module);
                    stack.push(mi.module);
                }
            }
        }
        out
    }

    /// The next free `<prefix or module name><n>` in the sheet's scope; a prefix
    /// ending in a digit gets `-` before the number.
    fn next_module_instance_name(&self, owner: Option<ModuleId>, module: &Module) -> String {
        let base = if module.prefix.is_empty() {
            &module.name
        } else {
            &module.prefix
        };
        let sep = if base.ends_with(|c: char| c.is_ascii_digit()) {
            "-"
        } else {
            ""
        };
        (1u64..)
            .map(|n| format!("{base}{sep}{n}"))
            .find(|c| !self.name_taken(owner, c, None, None))
            .unwrap_or_default()
    }

    /// Finds `name` among the variants of `module` (`""` = the base).
    fn module_variant_named(
        &self,
        module: ModuleId,
        name: &str,
    ) -> Result<Option<VariantDefId>, EcadError> {
        if name.trim().is_empty() {
            return Ok(None);
        }
        self.variant_def_by_name(Some(module), name)
            .map(|d| Some(d.id()))
            .ok_or_else(|| EcadError::caller(format!("{name:?} is not a variant of the module")))
    }

    /// `ModuleInstances.add(module, center, name, angle, moduleVariant)` on sheet
    /// `sheet` (§10.2): one port instance per port, none connected. Refused for a
    /// recursive placement (the sheet belongs to the module or to a module nested in
    /// it), a bad angle, a center out of range, an invalid or taken name, or an
    /// unknown module variant.
    pub fn add_module_instance(
        &mut self,
        sheet: SheetId,
        module: ModuleId,
        center: EcadPoint2D,
        name: &str,
        angle: f64,
        module_variant: &str,
    ) -> Result<ModuleInstanceId, EcadError> {
        let owner = self.sheet(sheet).ok_or_else(|| no_object("sheet"))?.owner();
        let m = self
            .module(module)
            .ok_or_else(|| EcadError::caller("the module belongs to a different schematic"))?
            .clone();
        if let Some(o) = owner
            && (o == module || self.nested_modules(module).contains(&o))
        {
            return Err(EcadError::caller("placing the module there would recurse"));
        }
        if !crate::units::is_schematic_angle(angle) {
            return Err(EcadError::caller(format!(
                "the angle {angle} is not one of 0, 90, 180, 270"
            )));
        }
        check_point(center)?;
        let name = if name.is_empty() {
            self.next_module_instance_name(owner, &m)
        } else {
            validate_part_name(name)?;
            if self.name_taken(owner, name, None, None) {
                return Err(EcadError::caller(format!(
                    "the name {name:?} is already in use"
                )));
            }
            store_upper(name)
        };
        let variant = self.module_variant_named(module, module_variant)?;
        let mi = ModuleInstance {
            id: ModuleInstanceId::fresh(),
            module,
            sheet,
            name,
            x: center.x(),
            y: center.y(),
            angle,
            mirror: false,
            offset: 0,
            module_variant: variant,
            locked: false,
        };
        let id = mi.id;
        self.module_instances.push(mi);
        let ports: Vec<PortId> = self
            .ports
            .iter()
            .filter(|p| p.module == module)
            .map(|p| p.id)
            .collect();
        for port in ports {
            self.port_instances.push(PortInstance {
                id: PortInstanceId::fresh(),
                module_instance: id,
                port,
                connected_bus: None,
            });
        }
        Ok(id)
    }

    /// `ModuleInstance.deleteMe` (§10.2): removes its port connections; the module,
    /// other instances and the nets stay.
    pub fn delete_module_instance(&mut self, id: ModuleInstanceId) -> Result<(), EcadError> {
        if self.module_instance(id).is_none() {
            return Err(no_object("module instance"));
        }
        self.remove_module_instance_objects(id);
        Ok(())
    }

    /// `ModuleInstance.name` (rw): upper-cased, unique in the sheet's scope.
    pub fn set_module_instance_name(
        &mut self,
        id: ModuleInstanceId,
        name: &str,
    ) -> Result<(), EcadError> {
        let mi = self
            .module_instance(id)
            .ok_or_else(|| no_object("module instance"))?;
        let owner = self.sheet(mi.sheet).and_then(Sheet::owner);
        validate_part_name(name)?;
        if self.name_taken(owner, name, None, Some(id)) {
            return Err(EcadError::caller(format!(
                "the name {name:?} is already in use"
            )));
        }
        if let Some(m) = find_mut(&mut self.module_instances, id) {
            m.name = store_upper(name);
        }
        Ok(())
    }

    /// `ModuleInstance.angle` (rw); tips move and wires follow.
    pub fn set_module_instance_angle(
        &mut self,
        id: ModuleInstanceId,
        angle: f64,
    ) -> Result<(), EcadError> {
        if !crate::units::is_schematic_angle(angle) {
            return Err(EcadError::caller(format!(
                "the angle {angle} is not one of 0, 90, 180, 270"
            )));
        }
        self.edit_module_instance(id, |m| m.angle = angle)
    }

    /// `ModuleInstance.mirror` (rw); tips move and wires follow.
    pub fn set_module_instance_mirror(
        &mut self,
        id: ModuleInstanceId,
        mirror: bool,
    ) -> Result<(), EcadError> {
        self.edit_module_instance(id, |m| m.mirror = mirror)
    }

    /// `ModuleInstance.center` (rw); tips move and wires follow.
    pub fn set_module_instance_center(
        &mut self,
        id: ModuleInstanceId,
        center: EcadPoint2D,
    ) -> Result<(), EcadError> {
        check_point(center)?;
        self.edit_module_instance(id, |m| {
            m.x = center.x();
            m.y = center.y();
        })
    }

    /// Locks or unlocks the placement.
    pub fn set_module_instance_locked(
        &mut self,
        id: ModuleInstanceId,
        locked: bool,
    ) -> Result<(), EcadError> {
        let m =
            find_mut(&mut self.module_instances, id).ok_or_else(|| no_object("module instance"))?;
        m.locked = locked;
        Ok(())
    }

    fn edit_module_instance(
        &mut self,
        id: ModuleInstanceId,
        f: impl FnOnce(&mut ModuleInstance),
    ) -> Result<(), EcadError> {
        if self.module_instance(id).is_none() {
            return Err(no_object("module instance"));
        }
        self.with_tips_following(
            |_| vec![id],
            |s| {
                if let Some(m) = find_mut(&mut s.module_instances, id) {
                    f(m);
                }
            },
        );
        Ok(())
    }

    /// `ModuleInstance.offset` (rw): 0 or a positive multiple of 100. A positive
    /// offset is only allowed on a schematic sheet, must not be used by any other
    /// module instance, and must not give a module part a name already in use.
    /// Setting the current value always succeeds.
    pub fn set_module_instance_offset(
        &mut self,
        id: ModuleInstanceId,
        offset: i32,
    ) -> Result<(), EcadError> {
        let mi = self
            .module_instance(id)
            .ok_or_else(|| no_object("module instance"))?;
        if mi.offset == offset {
            return Ok(());
        }
        if offset < 0 || offset % 100 != 0 {
            return Err(EcadError::caller(format!(
                "the offset {offset} is neither 0 nor a positive multiple of 100"
            )));
        }
        if offset > 0 && self.sheet(mi.sheet).and_then(Sheet::owner).is_some() {
            return Err(EcadError::caller(
                "a positive offset is only allowed on a schematic sheet",
            ));
        }
        if offset > 0
            && self
                .module_instances
                .iter()
                .any(|o| o.id != id && o.offset == offset)
        {
            return Err(EcadError::caller(format!(
                "another module instance already uses offset {offset}"
            )));
        }
        let mut trial = self.clone();
        if let Some(m) = find_mut(&mut trial.module_instances, id) {
            m.offset = offset;
        }
        let names = trial.board_parts();
        for (i, a) in names.iter().enumerate() {
            if names[..i].iter().any(|b| b.name == a.name) {
                return Err(EcadError::caller(format!(
                    "offset {offset} would name a part {}, which is already in use",
                    a.name
                )));
            }
        }
        *self = trial;
        Ok(())
    }

    /// `ModuleInstance.moduleVariant` (rw): `""` = the module's base variant.
    pub fn set_module_instance_variant(
        &mut self,
        id: ModuleInstanceId,
        name: &str,
    ) -> Result<(), EcadError> {
        let module = self
            .module_instance(id)
            .ok_or_else(|| no_object("module instance"))?
            .module;
        let v = self.module_variant_named(module, name)?;
        if let Some(m) = find_mut(&mut self.module_instances, id) {
            m.module_variant = v;
        }
        Ok(())
    }

    /// `ModuleInstance.area`: `(x1, y1, x2, y2)`, center ± dx/2, dy/2 with dx and dy
    /// swapped at 90 and 270.
    #[must_use]
    pub fn module_instance_area(&self, id: ModuleInstanceId) -> Option<(i32, i32, i32, i32)> {
        let mi = self.module_instance(id)?;
        let m = self.module(mi.module)?;
        let (ex, ey) = if matches!(mi.angle as i32, 90 | 270) {
            (m.dy / 2, m.dx / 2)
        } else {
            (m.dx / 2, m.dy / 2)
        };
        Some((mi.x - ex, mi.y - ey, mi.x + ex, mi.y + ey))
    }

    // ---------------------------------------------------------------- ports --

    /// `Module.ports`.
    #[must_use]
    pub fn module_ports(&self, module: ModuleId) -> Vec<&Port> {
        self.ports.iter().filter(|p| p.module == module).collect()
    }

    /// The port with id `id`.
    #[must_use]
    pub fn port(&self, id: PortId) -> Option<&Port> {
        find(&self.ports, id)
    }

    /// `Ports.itemByName` (case-insensitive).
    #[must_use]
    pub fn port_by_name(&self, module: ModuleId, name: &str) -> Option<&Port> {
        self.ports
            .iter()
            .find(|p| p.module == module && p.name.eq_ignore_ascii_case(name))
    }

    fn check_port_name(
        &self,
        module: ModuleId,
        name: &str,
        skip: Option<PortId>,
    ) -> Result<(), EcadError> {
        let spec = validate_port_name(name)?;
        for p in self
            .ports
            .iter()
            .filter(|p| p.module == module && Some(p.id) != skip)
        {
            if port_names_conflict(name, &p.name) {
                return Err(EcadError::caller_kind(
                    "port_name_overlap",
                    format!("the port name {name:?} overlaps port {}", p.name),
                ));
            }
        }
        if let Some(cur) = skip.and_then(|p| self.port(p))
            && cur.is_bus()
            && !spec.is_some_and(|s| s.is_multi_net())
        {
            return Err(EcadError::caller_kind(
                "port_bus_to_net",
                "a bus port cannot be renamed to a plain net name",
            ));
        }
        Ok(())
    }

    /// `Ports.add(name, side, coord, direction)` (§10.3): every instance of the
    /// module gets a port instance. Refused for an invalid or conflicting name, a
    /// coordinate outside the side, or another port at the same side and coordinate.
    pub fn add_port(
        &mut self,
        module: ModuleId,
        name: &str,
        side: PortBorderSides,
        coord: i32,
        direction: PortDirections,
    ) -> Result<PortId, EcadError> {
        let m = self.module(module).ok_or_else(|| no_object("module"))?;
        let name = store_upper(name);
        self.check_port_name(module, &name, None)?;
        if !coord_in_side(coord, side, m.dx, m.dy) {
            return Err(EcadError::caller(format!(
                "the coordinate {coord} lies outside the side"
            )));
        }
        if self
            .ports
            .iter()
            .any(|p| p.module == module && p.side == side && p.coord == coord)
        {
            return Err(EcadError::caller("another port sits there"));
        }
        let port = Port {
            id: PortId::fresh(),
            module,
            name,
            direction,
            side,
            coord,
        };
        let id = port.id;
        self.ports.push(port);
        let placed: Vec<ModuleInstanceId> = self
            .module_instances
            .iter()
            .filter(|mi| mi.module == module)
            .map(|mi| mi.id)
            .collect();
        for mi in placed {
            self.port_instances.push(PortInstance {
                id: PortInstanceId::fresh(),
                module_instance: mi,
                port: id,
                connected_bus: None,
            });
        }
        Ok(id)
    }

    /// `Port.name` (rw): the add rules; a bus port cannot become a plain net.
    pub fn set_port_name(&mut self, id: PortId, name: &str) -> Result<(), EcadError> {
        let module = self.port(id).ok_or_else(|| no_object("port"))?.module;
        let name = store_upper(name);
        self.check_port_name(module, &name, Some(id))?;
        if let Some(p) = find_mut(&mut self.ports, id) {
            p.name = name;
        }
        Ok(())
    }

    /// `Port.direction` (rw).
    pub fn set_port_direction(
        &mut self,
        id: PortId,
        direction: PortDirections,
    ) -> Result<(), EcadError> {
        let p = find_mut(&mut self.ports, id).ok_or_else(|| no_object("port"))?;
        p.direction = direction;
        Ok(())
    }

    /// `Port.side` (rw): the coordinate scales by new/old side length (rounded to
    /// the nearest unit); every instance's tip moves and wires follow.
    pub fn set_port_side(&mut self, id: PortId, side: PortBorderSides) -> Result<(), EcadError> {
        let p = self.port(id).ok_or_else(|| no_object("port"))?;
        let m = self.module(p.module).ok_or_else(|| no_object("module"))?;
        let coord = scaled_coord(
            p.coord,
            side_length(p.side, m.dx, m.dy),
            side_length(side, m.dx, m.dy),
        );
        if self
            .ports
            .iter()
            .any(|o| o.id != id && o.module == p.module && o.side == side && o.coord == coord)
        {
            return Err(EcadError::caller("another port sits there"));
        }
        self.move_port(id, side, coord);
        Ok(())
    }

    /// `Port.coord` (rw): within the side; every instance's tip moves and wires
    /// follow.
    pub fn set_port_coord(&mut self, id: PortId, coord: i32) -> Result<(), EcadError> {
        let p = self.port(id).ok_or_else(|| no_object("port"))?;
        let m = self.module(p.module).ok_or_else(|| no_object("module"))?;
        if !coord_in_side(coord, p.side, m.dx, m.dy) {
            return Err(EcadError::caller(format!(
                "the coordinate {coord} lies outside the side"
            )));
        }
        if self
            .ports
            .iter()
            .any(|o| o.id != id && o.module == p.module && o.side == p.side && o.coord == coord)
        {
            return Err(EcadError::caller("another port sits there"));
        }
        let side = p.side;
        self.move_port(id, side, coord);
        Ok(())
    }

    fn move_port(&mut self, id: PortId, side: PortBorderSides, coord: i32) {
        let module = self.port(id).map(|p| p.module);
        self.with_tips_following(
            |s| {
                s.module_instances
                    .iter()
                    .filter(|mi| Some(mi.module) == module)
                    .map(|mi| mi.id)
                    .collect()
            },
            |s| {
                if let Some(p) = find_mut(&mut s.ports, id) {
                    p.side = side;
                    p.coord = coord;
                }
            },
        );
    }

    /// `Port.deleteMe`: removes all its port instances and their connections.
    pub fn delete_port(&mut self, id: PortId) -> Result<(), EcadError> {
        if self.port(id).is_none() {
            return Err(no_object("port"));
        }
        let pis: Vec<PortInstanceId> = self
            .port_instances
            .iter()
            .filter(|p| p.port == id)
            .map(|p| p.id)
            .collect();
        self.detach_ports(&pis);
        self.port_instances.retain(|p| p.port != id);
        self.ports.retain(|p| p.id != id);
        Ok(())
    }

    /// `Port.nets`: the nets on parent sheets connected to any instance of the port,
    /// in net order.
    #[must_use]
    pub fn port_connected_nets(&self, id: PortId) -> Vec<NetId> {
        let pis: Vec<PortInstanceId> = self
            .port_instances
            .iter()
            .filter(|p| p.port == id)
            .map(|p| p.id)
            .collect();
        self.nets
            .iter()
            .filter(|n| {
                self.segments.iter().any(|s| {
                    s.owner == SegmentOwner::Net(n.id) && s.ports.iter().any(|p| pis.contains(p))
                })
            })
            .map(|n| n.id())
            .collect()
    }

    // ------------------------------------------------------- port instances --

    /// The port instance with id `id`.
    #[must_use]
    pub fn port_instance(&self, id: PortInstanceId) -> Option<&PortInstance> {
        find(&self.port_instances, id)
    }

    /// `ModuleInstance.portInstances`.
    #[must_use]
    pub fn module_instance_ports(&self, id: ModuleInstanceId) -> Vec<&PortInstance> {
        self.port_instances
            .iter()
            .filter(|p| p.module_instance == id)
            .collect()
    }

    /// `PortInstance.side` (the port's side).
    #[must_use]
    pub fn port_instance_side(&self, id: PortInstanceId) -> Option<PortBorderSides> {
        self.port(self.port_instance(id)?.port).map(Port::side)
    }

    /// `PortInstance.coord` (the port's coordinate).
    #[must_use]
    pub fn port_instance_coord(&self, id: PortInstanceId) -> Option<i32> {
        self.port(self.port_instance(id)?.port).map(Port::coord)
    }

    /// `PortInstance.side` (rw): sets the port's side.
    pub fn set_port_instance_side(
        &mut self,
        id: PortInstanceId,
        side: PortBorderSides,
    ) -> Result<(), EcadError> {
        let port = self
            .port_instance(id)
            .ok_or_else(|| no_object("port instance"))?
            .port;
        self.set_port_side(port, side)
    }

    /// `PortInstance.coord` (rw): sets the port's coordinate.
    pub fn set_port_instance_coord(
        &mut self,
        id: PortInstanceId,
        coord: i32,
    ) -> Result<(), EcadError> {
        let port = self
            .port_instance(id)
            .ok_or_else(|| no_object("port instance"))?
            .port;
        self.set_port_coord(port, coord)
    }

    /// `PortInstance.x`/`y`: the tip in module-local coordinates.
    #[must_use]
    pub fn port_instance_local_tip(&self, id: PortInstanceId) -> Option<(i32, i32)> {
        let pi = self.port_instance(id)?;
        let p = self.port(pi.port)?;
        let m = self.module(p.module)?;
        Some(port_tip(p.side, p.coord, m.dx, m.dy))
    }

    /// The tip on the sheet (where nets connect).
    #[must_use]
    pub fn port_instance_position(&self, id: PortInstanceId) -> Option<EcadPoint2D> {
        let (x, y) = self.port_instance_local_tip(id)?;
        let mi = self.module_instance(self.port_instance(id)?.module_instance)?;
        Some(mi.transform(x, y))
    }

    /// The sheet of a port instance.
    #[must_use]
    pub fn port_instance_sheet(&self, id: PortInstanceId) -> Option<SheetId> {
        self.module_instance(self.port_instance(id)?.module_instance)
            .map(|m| m.sheet)
    }

    /// `PortInstance.netMapping`: for a bus port with an attached bus, the port's
    /// members against the bus's members in order; empty otherwise.
    #[must_use]
    pub fn port_instance_net_mapping(&self, id: PortInstanceId) -> Vec<PortNetMappingEntry> {
        let Some(pi) = self.port_instance(id) else {
            return Vec::new();
        };
        let (Some(port), Some(bus)) = (
            self.port(pi.port),
            pi.connected_bus.and_then(|b| find(&self.busses, b)),
        ) else {
            return Vec::new();
        };
        if !port.is_bus() {
            return Vec::new();
        }
        let (Ok(inner), Ok(outer)) = (BusSpec::parse(&port.name), BusSpec::parse(bus.name()))
        else {
            return Vec::new();
        };
        inner
            .members()
            .iter()
            .zip(outer.members())
            .map(|(a, b): (&BusMember, &BusMember)| PortNetMappingEntry {
                internal_bus_spec: a.text(),
                external_bus_spec: b.text(),
            })
            .collect()
    }

    /// Attaches a parent-sheet bus to a bus port instance (the bus command's entry
    /// point); `None` detaches. Refused for a plain port or a bus of another sheet.
    pub fn set_port_instance_bus(
        &mut self,
        id: PortInstanceId,
        bus: Option<BusId>,
    ) -> Result<(), EcadError> {
        let pi = self
            .port_instance(id)
            .ok_or_else(|| no_object("port instance"))?;
        let port = self.port(pi.port).ok_or_else(|| no_object("port"))?;
        if let Some(b) = bus {
            if !port.is_bus() {
                return Err(EcadError::caller("only a bus port takes a bus"));
            }
            let sheet = self.port_instance_sheet(id);
            if !self
                .segments
                .iter()
                .any(|s| s.owner == SegmentOwner::Bus(b) && Some(s.sheet) == sheet)
            {
                return Err(EcadError::caller("the bus is not on the instance's sheet"));
            }
        }
        if let Some(p) = find_mut(&mut self.port_instances, id) {
            p.connected_bus = bus;
        }
        Ok(())
    }

    /// Runs `change`, moving the wire ends that lay on the tips of the given module
    /// instances' port instances to the tips' new positions.
    fn with_tips_following(
        &mut self,
        affected: impl FnOnce(&Self) -> Vec<ModuleInstanceId>,
        change: impl FnOnce(&mut Self),
    ) {
        let mis = affected(self);
        let before: Vec<(PortInstanceId, Option<EcadPoint2D>)> = self
            .port_instances
            .iter()
            .filter(|p| mis.contains(&p.module_instance))
            .map(|p| (p.id, self.port_instance_position(p.id)))
            .collect();
        change(self);
        for (pi, old) in before {
            let (Some(old), Some(new)) = (old, self.port_instance_position(pi)) else {
                continue;
            };
            if old == new {
                continue;
            }
            let wires: Vec<_> = self
                .segments
                .iter()
                .filter(|s| s.ports.contains(&pi))
                .flat_map(|s| s.wires.iter().copied())
                .collect();
            for w in &mut self.wires {
                if wires.contains(&w.id) {
                    if w.start == old {
                        w.start = new;
                    }
                    if w.end == old {
                        w.end = new;
                    }
                }
            }
        }
    }
}

/// One element a linked board needs: a part with a package, once per placement.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BoardPart {
    /// The element name (hierarchical for module parts).
    pub name: String,
    /// The part.
    pub part: PartId,
    /// The module instances from the schematic down to the part's module (empty for
    /// a schematic part).
    pub module_path: Vec<ModuleInstanceId>,
    /// The value in the variant that applies.
    pub value: String,
    /// The package.
    pub package: String,
    /// Whether the part takes a user value.
    pub user_value: bool,
    /// Populated in the variant that applies.
    pub populate: bool,
}

/// One signal of a linked board ([`Schematic::board_signals`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BoardSignal {
    /// The signal name.
    pub name: String,
    /// The net class of the top-most net.
    pub class: usize,
    /// Every pin of the joined nets, with the module instances placing it.
    pub pins: Vec<(PinId, Vec<ModuleInstanceId>)>,
}

/// A part name with a positive offset applied: the trailing digits (at most the
/// last nine) as a number plus the offset (`R1` → `R101`, `R01` → `R101`); a name
/// without trailing digits gets the offset appended (`LED` → `LED100`).
#[must_use]
pub fn offset_part_name(name: &str, offset: i32) -> String {
    let head_len = name.trim_end_matches(|c: char| c.is_ascii_digit()).len();
    let (head, digits) = name.split_at(head_len);
    if digits.is_empty() {
        return format!("{name}{offset}");
    }
    let (kept, counted) = digits.split_at(digits.len().saturating_sub(9));
    let n = counted.parse::<u64>().unwrap_or(0) + u64::try_from(offset).unwrap_or(0);
    format!("{head}{kept}{n}")
}

/// The name a part of a module gets one level up, through instance `mi`: with
/// offset 0, or a name that is already hierarchical, `<instance>:<name>`; otherwise
/// the offset applied to the name.
#[must_use]
pub fn hierarchical_part_name(mi: &ModuleInstance, name: &str) -> String {
    if mi.offset == 0 || name.contains(':') {
        format!("{}:{name}", mi.name)
    } else {
        offset_part_name(name, mi.offset)
    }
}

impl Schematic {
    /// Every element a linked board needs: each part with a package in the
    /// schematic, and each part with a package in a placed module once per placement
    /// (names built from the innermost instance outwards). Population and value
    /// follow the active variant for schematic parts and the placing instance's
    /// module variant for module parts.
    #[must_use]
    pub fn board_parts(&self) -> Vec<BoardPart> {
        let mut out = Vec::new();
        self.collect_board_parts(None, &mut Vec::new(), &mut out);
        out
    }

    /// The scope (owning module, `None` for the schematic) of a net: the owner of the
    /// sheet its first segment lies on.
    fn net_scope(&self, net: NetId) -> Option<Option<ModuleId>> {
        let seg = self.net_segments(net).into_iter().next()?;
        Some(self.sheet(seg.sheet).and_then(Sheet::owner))
    }

    /// Every signal a linked board needs, the schematic flattened through its module
    /// instances. Each net of the schematic is one node, and each net of a module is
    /// one node per placement of the module. A module net named like one of the
    /// module's ports joins the parent net the port's instance connects to. Every
    /// group of joined nodes becomes one signal named after its top-most node: the
    /// net name in the schematic, or for a module net the name built from the
    /// placing instances the way part names are (`AMP1:IN`, or the offset form).
    #[must_use]
    pub fn board_signals(&self) -> Vec<BoardSignal> {
        let mut nodes: Vec<(Vec<ModuleInstanceId>, NetId)> = Vec::new();
        self.collect_net_nodes(None, &mut Vec::new(), &mut nodes);
        let mut parent: Vec<usize> = (0..nodes.len()).collect();
        fn root(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        for i in 0..nodes.len() {
            let (path, net) = nodes[i].clone();
            for seg in self.net_segments(net) {
                for pi in &seg.ports {
                    let Some(pi) = self.port_instance(*pi) else {
                        continue;
                    };
                    let (Some(port), Some(mi)) =
                        (self.port(pi.port), self.module_instance(pi.module_instance))
                    else {
                        continue;
                    };
                    let mut inner_path = path.clone();
                    inner_path.push(mi.id);
                    for (j, (p, n)) in nodes.iter().enumerate() {
                        if *p == inner_path
                            && self.net(*n).is_some_and(|x| x.name() == port.name)
                            && self.net_scope(*n) == Some(Some(mi.module))
                        {
                            let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                            if a != b {
                                parent[a.max(b)] = a.min(b);
                            }
                        }
                    }
                }
            }
        }
        let mut out: Vec<BoardSignal> = Vec::new();
        let mut slot: Vec<Option<usize>> = vec![None; nodes.len()];
        for (i, (path, net)) in nodes.iter().enumerate() {
            let r = root(&mut parent, i);
            let pins: Vec<(PinId, Vec<ModuleInstanceId>)> = self
                .net_pins(*net)
                .into_iter()
                .map(|p| (p, path.clone()))
                .collect();
            if let Some(k) = slot[r] {
                out[k].pins.extend(pins);
                continue;
            }
            let Some(n) = self.net(*net) else { continue };
            let mut name = n.name().to_owned();
            for mi in path.iter().rev().filter_map(|m| self.module_instance(*m)) {
                name = hierarchical_part_name(mi, &name);
            }
            slot[r] = Some(out.len());
            out.push(BoardSignal {
                name,
                class: n.net_class(),
                pins,
            });
        }
        out
    }

    fn collect_net_nodes(
        &self,
        scope: Option<ModuleId>,
        path: &mut Vec<ModuleInstanceId>,
        out: &mut Vec<(Vec<ModuleInstanceId>, NetId)>,
    ) {
        for n in self.nets() {
            if self.net_scope(n.id()) == Some(scope) {
                out.push((path.clone(), n.id()));
            }
        }
        let placed: Vec<(ModuleInstanceId, ModuleId)> = self
            .module_instances
            .iter()
            .filter(|m| self.sheet(m.sheet).and_then(Sheet::owner) == scope)
            .map(|m| (m.id, m.module))
            .collect();
        for (mi, module) in placed {
            path.push(mi);
            self.collect_net_nodes(Some(module), path, out);
            path.pop();
        }
    }

    fn collect_board_parts(
        &self,
        scope: Option<ModuleId>,
        path: &mut Vec<ModuleInstanceId>,
        out: &mut Vec<BoardPart>,
    ) {
        let variant = match path.last() {
            None => self.active_variant,
            Some(mi) => self.module_instance(*mi).and_then(|m| m.module_variant),
        };
        for part in self.parts_in_scope(scope) {
            if part.definition.package.is_empty() {
                continue;
            }
            let mut name = part.name.clone();
            for mi in path.iter().rev().filter_map(|m| self.module_instance(*m)) {
                name = hierarchical_part_name(mi, &name);
            }
            let setting = variant.and_then(|d| part.variants.iter().find(|v| v.def == d));
            out.push(BoardPart {
                name,
                part: part.id,
                module_path: path.clone(),
                value: setting
                    .filter(|v| !v.value.is_empty())
                    .map_or_else(|| part.value.clone(), |v| v.value.clone()),
                package: part.definition.package.clone(),
                user_value: part.definition.user_value,
                populate: setting.is_none_or(|v| v.populate),
            });
        }
        let placed: Vec<(ModuleInstanceId, ModuleId)> = self
            .module_instances
            .iter()
            .filter(|m| self.sheet(m.sheet).and_then(Sheet::owner) == scope)
            .map(|m| (m.id, m.module))
            .collect();
        for (mi, module) in placed {
            path.push(mi);
            self.collect_board_parts(Some(module), path, out);
            path.pop();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{BendStyles, NetMergePolicies};

    const IN: i32 = 812_800;
    const TOP: PortBorderSides = PortBorderSides::TopBorderSide;
    const LEFT: PortBorderSides = PortBorderSides::LeftBorderSide;
    const RIGHT: PortBorderSides = PortBorderSides::RightBorderSide;
    const IO: PortDirections = PortDirections::IOPortDirection;

    fn p(x: i32, y: i32) -> EcadPoint2D {
        EcadPoint2D::create(x, y)
    }

    fn setup() -> (Schematic, SheetId, ModuleId) {
        let mut sch = Schematic::new("m.sch");
        let s = sch.sheets()[0].id();
        let m = sch.add_module("amp", "", None, None).unwrap();
        (sch, s, m)
    }

    #[test]
    fn add_module_defaults_and_lookup() {
        let (mut sch, _, m) = setup();
        let module = sch.module(m).unwrap();
        assert_eq!(
            (module.name(), module.dx(), module.dy()),
            ("AMP", 9_753_600, 6_502_400)
        );
        assert_eq!(sch.module_sheets(m).len(), 1);
        assert_eq!(sch.module_by_name("amp.MOD").unwrap().id(), m);
        assert!(
            sch.module_by_name("ampé").is_none(),
            "multi-byte names do not panic"
        );
        assert!(sch.add_module("AMP", "", None, None).is_err());
        assert!(sch.add_module("A B", "", None, None).is_err());
        assert!(sch.add_module("X", "", Some(-1), None).is_err());
        assert!(sch.add_module("X", "", Some(320_000_001), None).is_err());
        assert_eq!(
            sch.sheets().len(),
            1,
            "module sheets are not schematic sheets"
        );
        assert!(sch.delete_sheet(sch.module_sheets(m)[0].id()).is_err());
    }

    #[test]
    fn instance_names_and_prefix_digit_separator() {
        let (mut sch, s, m) = setup();
        let a = sch.add_module_instance(s, m, p(0, 0), "", 0.0, "").unwrap();
        assert_eq!(sch.module_instance(a).unwrap().name(), "AMP1");
        sch.set_module_prefix(m, "amp2").unwrap();
        let b = sch.add_module_instance(s, m, p(0, 0), "", 0.0, "").unwrap();
        assert_eq!(sch.module_instance(b).unwrap().name(), "AMP2-1");
        assert!(
            sch.add_module_instance(s, m, p(0, 0), "amp1", 0.0, "")
                .is_err()
        );
        sch.set_module_instance_name(b, "left").unwrap();
        assert_eq!(sch.module_instance(b).unwrap().name(), "LEFT");
        assert!(sch.set_module_instance_name(b, "amp1").is_err());
        assert!(
            sch.add_module_instance(s, m, p(0, 0), "", 45.0, "")
                .is_err()
        );
        assert!(
            sch.add_module_instance(s, m, p(700_000_000, 0), "", 0.0, "")
                .is_err()
        );
        assert!(
            sch.add_module_instance(s, m, p(0, 0), "", 0.0, "nope")
                .is_err()
        );
    }

    #[test]
    fn recursion_is_refused() {
        let (mut sch, _, m) = setup();
        let inner = sch.add_module("inner", "", None, None).unwrap();
        let ms = sch.module_sheets(m)[0].id();
        let is = sch.module_sheets(inner)[0].id();
        assert!(
            sch.add_module_instance(ms, m, p(0, 0), "", 0.0, "")
                .is_err()
        );
        sch.add_module_instance(ms, inner, p(0, 0), "", 0.0, "")
            .unwrap();
        assert!(
            sch.add_module_instance(is, m, p(0, 0), "", 0.0, "")
                .is_err(),
            "nested"
        );
    }

    #[test]
    fn offsets() {
        let (mut sch, s, m) = setup();
        let a = sch.add_module_instance(s, m, p(0, 0), "", 0.0, "").unwrap();
        let b = sch.add_module_instance(s, m, p(0, 0), "", 0.0, "").unwrap();
        sch.set_module_instance_offset(a, 100).unwrap();
        assert!(sch.set_module_instance_offset(b, 100).is_err(), "unique");
        assert!(sch.set_module_instance_offset(b, 150).is_err());
        assert!(sch.set_module_instance_offset(b, -100).is_err());
        sch.set_module_instance_offset(b, 200).unwrap();
        let other = sch.add_module("other", "", None, None).unwrap();
        let ms = sch.module_sheets(other)[0].id();
        let n = sch
            .add_module_instance(ms, m, p(0, 0), "", 0.0, "")
            .unwrap();
        assert!(
            sch.set_module_instance_offset(n, 300).is_err(),
            "module sheet"
        );
    }

    #[test]
    fn ports_and_instances() {
        let (mut sch, s, m) = setup();
        let a = sch.add_module_instance(s, m, p(0, 0), "", 0.0, "").unwrap();
        let port = sch.add_port(m, "d[0..7]", LEFT, 0, IO).unwrap();
        assert_eq!(sch.port(port).unwrap().name(), "D[0..7]");
        assert!(sch.port(port).unwrap().is_bus());
        // The placed instance got a port instance.
        let pis = sch.module_instance_ports(a);
        assert_eq!(pis.len(), 1);
        assert_eq!(
            sch.port_instance_position(pis[0].id()),
            Some(p(-9_753_600 / 2 - 1_625_600, 0))
        );
        assert!(sch.add_port(m, "D3", TOP, 0, IO).is_err(), "inside the bus");
        assert!(sch.add_port(m, "D[4..9]", TOP, 0, IO).is_err(), "overlap");
        assert!(sch.add_port(m, "X", LEFT, 0, IO).is_err(), "same place");
        assert!(
            sch.add_port(m, "X", TOP, 9_753_600, IO).is_err(),
            "outside the side"
        );
        assert!(sch.add_port(m, "A:B", TOP, 0, IO).is_err());
        let single = sch.add_port(m, "E[3]", TOP, 0, IO).unwrap();
        assert!(!sch.port(single).unwrap().is_bus());
        assert!(
            sch.set_port_name(port, "Q").is_err(),
            "bus port to plain net"
        );
        sch.set_port_name(port, "Q[0..1]").unwrap();
    }

    fn port_kind(sch: &mut Schematic, m: ModuleId, name: &str) -> Option<&'static str> {
        sch.add_port(m, name, TOP, 0, IO).unwrap_err().kind()
    }

    #[test]
    fn port_name_checks_run_in_their_fixed_order() {
        let (mut sch, _, m) = setup();
        assert_eq!(port_kind(&mut sch, m, ""), Some("name.empty"));
        // A space is looked for before ':' even when ':' comes first in the text.
        let e = sch.add_port(m, "A:B C", TOP, 0, IO).unwrap_err();
        assert_eq!(e.kind(), Some("name.forbidden_char"));
        assert!(e.text().contains("' '"), "{}", e.text());
        let e = sch.add_port(m, "A:B;C", TOP, 0, IO).unwrap_err();
        assert!(e.text().contains("';'"), "{}", e.text());
        assert_eq!(
            port_kind(&mut sch, m, "A\u{1}"),
            Some("name.forbidden_char")
        );
        assert_eq!(
            port_kind(&mut sch, m, "A\u{7f}"),
            Some("name.forbidden_char")
        );
        // Forbidden characters win over a broken bus specification.
        assert_eq!(
            port_kind(&mut sch, m, "D[0..1 "),
            Some("name.forbidden_char")
        );
        assert_eq!(port_kind(&mut sch, m, "D[0..1"), Some("port_bus_invalid"));
        assert_eq!(port_kind(&mut sch, m, "D[3..1]"), Some("port_bus_invalid"));
        assert_eq!(port_kind(&mut sch, m, ",]"), Some("port_bus_invalid"));
    }

    #[test]
    fn port_names_are_bus_parsed_only_with_brackets_or_commas() {
        let (mut sch, _, m) = setup();
        let plain = sch.add_port(m, "d7", TOP, 0, IO).unwrap();
        assert_eq!(sch.port(plain).unwrap().name(), "D7", "stored upper case");
        assert!(!sch.port(plain).unwrap().is_bus());
        let list = sch.add_port(m, "a,b", TOP, 812_800, IO).unwrap();
        assert!(sch.port(list).unwrap().is_bus());
        // A plain name inside another port's bus overlaps, as does a shared member.
        assert_eq!(port_kind(&mut sch, m, "A"), Some("port_name_overlap"));
        assert_eq!(port_kind(&mut sch, m, "b,c"), Some("port_name_overlap"));
        assert_eq!(port_kind(&mut sch, m, "D7"), Some("port_name_overlap"));
    }

    #[test]
    fn port_overlap_is_checked_before_bus_to_net() {
        let (mut sch, _, m) = setup();
        let bus = sch.add_port(m, "D[0..3]", TOP, 0, IO).unwrap();
        sch.add_port(m, "CLK", TOP, 812_800, IO).unwrap();
        // Renaming the bus port to a used plain name: the overlap wins.
        let e = sch.set_port_name(bus, "CLK").unwrap_err();
        assert_eq!(e.kind(), Some("port_name_overlap"));
        let e = sch.set_port_name(bus, "RST").unwrap_err();
        assert_eq!(e.kind(), Some("port_bus_to_net"));
        assert_eq!(e.code(), 3);
        // A single-member bus specification is still a plain net.
        let e = sch.set_port_name(bus, "E[3]").unwrap_err();
        assert_eq!(e.kind(), Some("port_bus_to_net"));
        sch.set_port_name(bus, "e[4..5]").unwrap();
        assert_eq!(sch.port(bus).unwrap().name(), "E[4..5]");
    }

    #[test]
    fn side_change_scales_coord_and_dx_respects_ports() {
        let (mut sch, _, m) = setup();
        let port = sch.add_port(m, "A", TOP, 3_000_001, IO).unwrap();
        sch.set_port_side(port, LEFT).unwrap();
        // 3 000 001 × 6 502 400 / 9 753 600 = 2 000 000.67 → 2 000 001.
        assert_eq!(sch.port(port).unwrap().coord(), 2_000_001);
        assert!(sch.set_module_dy(m, 3_000_000).is_err());
        sch.set_module_dy(m, 4_000_002).unwrap();
        assert!(sch.set_port_coord(port, 2_000_002).is_err());
    }

    #[test]
    fn nets_connect_to_port_tips_and_wires_follow() {
        let (mut sch, s, m) = setup();
        let port = sch.add_port(m, "IN", RIGHT, 0, IO).unwrap();
        let a = sch
            .add_module_instance(s, m, p(0, 0), "", 90.0, "")
            .unwrap();
        let pi = sch.module_instance_ports(a)[0].id();
        // Right side rotated 90° CCW points up.
        let tip = sch.port_instance_position(pi).unwrap();
        assert_eq!(tip, p(0, 9_753_600 / 2 + 1_625_600));
        let r = sch
            .add_by_path(
                s,
                &[tip, p(0, tip.y() + 5 * IN)],
                "SIG",
                None,
                NetMergePolicies::FailOnConflictNetMergePolicy,
                BendStyles::HorizontalThenVerticalBendStyle,
            )
            .unwrap();
        assert_eq!(sch.net_ports(r.net), [pi]);
        assert_eq!(sch.port_connected_nets(port), [r.net]);
        assert_eq!(sch.port_instance_net(pi), Some(r.net));
        sch.set_module_instance_center(a, p(IN, 0)).unwrap();
        let w = sch.wire(r.wires[0]).unwrap();
        assert_eq!(
            w.start(),
            sch.port_instance_position(pi).unwrap(),
            "wire followed"
        );
        sch.set_module_instance_mirror(a, true).unwrap();
        sch.set_module_instance_angle(a, 0.0).unwrap();
        // Mirrored at 0°: the right side faces left.
        let tip = sch.port_instance_position(pi).unwrap();
        assert_eq!(tip, p(IN - 9_753_600 / 2 - 1_625_600, 0));
        assert_eq!(sch.wire(r.wires[0]).unwrap().start(), tip);
        sch.delete_module_instance(a).unwrap();
        assert!(sch.port_connected_nets(port).is_empty());
        assert!(sch.net(r.net).is_some(), "the net stays");
    }

    #[test]
    fn area_swaps_at_quarter_turns() {
        let (mut sch, s, m) = setup();
        let a = sch
            .add_module_instance(s, m, p(0, 0), "", 270.0, "")
            .unwrap();
        assert_eq!(
            sch.module_instance_area(a),
            Some((-3_251_200, -4_876_800, 3_251_200, 4_876_800))
        );
    }

    #[test]
    fn delete_module_rules() {
        let (mut sch, s, m) = setup();
        let a = sch.add_module_instance(s, m, p(0, 0), "", 0.0, "").unwrap();
        assert!(sch.delete_module(m).is_err(), "placed");
        sch.delete_module_instance(a).unwrap();
        let ms = sch.module_sheets(m)[0].id();
        sch.set_sheet_open_in_editor(ms, true).unwrap();
        assert!(sch.delete_module(m).is_err(), "open");
        sch.set_sheet_open_in_editor(ms, false).unwrap();
        sch.add_port(m, "A", TOP, 0, IO).unwrap();
        sch.add_variant_def(Some(m), "Lite").unwrap();
        sch.delete_module(m).unwrap();
        assert!(sch.modules().is_empty() && sch.ports.is_empty());
        assert!(sch.variant_defs(Some(m)).is_empty());
        assert!(sch.sheet(ms).is_none());
    }

    #[test]
    fn module_variants_on_instances() {
        let (mut sch, s, m) = setup();
        let v = sch.add_variant_def(Some(m), "Lite").unwrap();
        let a = sch
            .add_module_instance(s, m, p(0, 0), "", 0.0, "lite")
            .unwrap();
        assert_eq!(sch.module_instance(a).unwrap().module_variant(), Some(v));
        sch.rename_variant_def(v, "Small").unwrap();
        assert_eq!(sch.module_instance(a).unwrap().module_variant(), Some(v));
        sch.delete_variant_def(v).unwrap();
        assert_eq!(sch.module_instance(a).unwrap().module_variant(), None);
        // A schematic variant is not a variant of the module.
        sch.add_variant_def(None, "Top").unwrap();
        assert!(sch.set_module_instance_variant(a, "Top").is_err());
    }

    #[test]
    fn bus_port_net_mapping() {
        let (mut sch, s, m) = setup();
        let port = sch.add_port(m, "D[0..3]", LEFT, 0, IO).unwrap();
        let plain = sch.add_port(m, "CLK", TOP, 0, IO).unwrap();
        let a = sch.add_module_instance(s, m, p(0, 0), "", 0.0, "").unwrap();
        let bus = sch
            .insert_bus(s, "A[0..3]", &[(p(0, 0), p(IN, 0))])
            .unwrap();
        let pis = sch.module_instance_ports(a);
        let bus_pi = pis.iter().find(|x| x.port() == port).unwrap().id();
        let plain_pi = pis.iter().find(|x| x.port() == plain).unwrap().id();
        assert!(sch.port_instance_net_mapping(bus_pi).is_empty());
        sch.set_port_instance_bus(bus_pi, Some(bus)).unwrap();
        assert_eq!(
            sch.port_instance_net_mapping(bus_pi),
            [PortNetMappingEntry {
                internal_bus_spec: "D[0..3]".into(),
                external_bus_spec: "A[0..3]".into()
            }]
        );
        assert!(sch.set_port_instance_bus(plain_pi, Some(bus)).is_err());
    }

    #[test]
    fn offset_part_names() {
        assert_eq!(offset_part_name("R1", 100), "R101");
        assert_eq!(offset_part_name("R12", 100), "R112");
        assert_eq!(offset_part_name("R01", 100), "R101");
        assert_eq!(offset_part_name("LED", 200), "LED200");
        assert_eq!(offset_part_name("X1234567890", 100), "X1234567990");
    }

    #[test]
    fn module_parts_on_the_board() {
        use crate::schematic::fixtures::place;
        let mut sch = Schematic::new("m.sch");
        let top_sheet = sch.sheets()[0].id();
        let sub = sch.add_module("sub", "", None, None).unwrap();
        let top = sch.add_module("top", "", None, None).unwrap();
        let sub_sheet = sch.module_sheets(sub)[0].id();
        let top_mod_sheet = sch.module_sheets(top)[0].id();
        place(&mut sch, sub_sheet, "R", 0, 0);
        place(&mut sch, top_mod_sheet, "R", 0, 0);
        sch.add_module_instance(top_mod_sheet, sub, p(0, 0), "", 0.0, "")
            .unwrap();
        let t = sch
            .add_module_instance(top_sheet, top, p(0, 0), "", 0.0, "")
            .unwrap();
        place(&mut sch, top_sheet, "R", 0, 0);
        let names = |s: &Schematic| {
            let mut v: Vec<String> = s.board_parts().into_iter().map(|b| b.name).collect();
            v.sort();
            v
        };
        assert_eq!(names(&sch), ["R1", "TOP1:R1", "TOP1:SUB1:R1"]);
        sch.set_module_instance_offset(t, 100).unwrap();
        assert_eq!(names(&sch), ["R1", "R101", "TOP1:SUB1:R1"]);
        let deep = sch
            .board_parts()
            .into_iter()
            .find(|b| b.module_path.len() == 2)
            .unwrap();
        assert_eq!(deep.module_path[0], t);
    }

    #[test]
    fn board_signals_flatten_module_nets_through_their_ports() {
        use crate::schematic::fixtures::place;
        let (mut sch, s, m) = setup();
        let ms = sch.module_sheets(m)[0].id();
        sch.add_port(m, "IN", RIGHT, 0, IO).unwrap();
        // Inside the module: a resistor pin on net IN and its other pin on net LOCAL.
        let r = place(&mut sch, ms, "R", 0, 0);
        let pins: Vec<EcadPoint2D> = sch
            .instance_pins(r)
            .iter()
            .map(|p| sch.pin_position(p.id()).unwrap())
            .collect();
        for (pin, name) in [(pins[0], "IN"), (pins[1], "LOCAL")] {
            sch.add_by_path(
                ms,
                &[pin, p(pin.x(), pin.y() + 3 * IN)],
                name,
                None,
                NetMergePolicies::FailOnConflictNetMergePolicy,
                BendStyles::HorizontalThenVerticalBendStyle,
            )
            .unwrap();
        }
        let a = sch.add_module_instance(s, m, p(0, 0), "", 0.0, "").unwrap();
        let tip = sch
            .port_instance_position(sch.module_instance_ports(a)[0].id())
            .unwrap();
        sch.add_by_path(
            s,
            &[tip, p(tip.x() + 5 * IN, tip.y())],
            "SIG",
            None,
            NetMergePolicies::FailOnConflictNetMergePolicy,
            BendStyles::HorizontalThenVerticalBendStyle,
        )
        .unwrap();
        let sigs = sch.board_signals();
        let names: Vec<&str> = sigs.iter().map(|x| x.name.as_str()).collect();
        assert_eq!(
            names,
            ["SIG", "AMP1:LOCAL"],
            "IN joins SIG through the port"
        );
        assert_eq!(sigs[0].pins.len(), 1);
        assert_eq!(sigs[0].pins[0].1, [a]);
        assert_eq!(sigs[1].pins.len(), 1);
    }

    #[test]
    fn offsets_that_clash_are_refused() {
        use crate::schematic::fixtures::place;
        let (mut sch, s, m) = setup();
        let ms = sch.module_sheets(m)[0].id();
        place(&mut sch, ms, "R", 0, 0);
        let a = sch.add_module_instance(s, m, p(0, 0), "", 0.0, "").unwrap();
        let other = sch.add_module("other", "", None, None).unwrap();
        let b = sch
            .add_module_instance(s, other, p(0, 0), "", 0.0, "")
            .unwrap();
        let r = place(&mut sch, s, "R", 0, 0);
        let part = sch.instance(r).unwrap().part();
        sch.set_part_name(part, "R101").unwrap();
        assert!(
            sch.set_module_instance_offset(a, 100).is_err(),
            "R1 + 100 = R101 is taken"
        );
        assert_eq!(sch.module_instance(a).unwrap().offset(), 0);
        sch.set_module_instance_offset(a, 200).unwrap();
        assert!(
            sch.set_module_instance_offset(b, 200).is_err(),
            "any module's instance"
        );
        sch.set_module_instance_offset(a, 200).unwrap();
        sch.set_module_instance_offset(b, 0).unwrap();
    }
}
