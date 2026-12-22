//! Libraries (§14): symbols with pins, packages with pads and SMDs, device sets
//! with gates, devices and technologies, and 3D packages.
//!
//! Every creator and setter works only in a library document: a library embedded in
//! a board or schematic is read-only. Names follow §2.4 and are looked up
//! case-insensitively. A device set's [`part_definition`](Library::part_definition)
//! is what the schematic places.

use crate::enums::{
    ContactSolderMasks, GateAddLevels, PadShapes, PinDirections, PinFunctions, PinLengths,
    PinVisibles, RouteConnect,
};
use crate::error::EcadError;
use crate::frame::{Frame, FrameContainer};
use crate::ids::{
    DeviceId, DeviceSetId, GateId, LibraryId, Package3dId, PackageId, PadId, SmdId, SymbolId,
};
use crate::layers::{DocumentKind, Grid, Layers};
use crate::names::{
    device_name_ok, device_set_package_symbol_name_ok, gate_pin_pad_smd_name_ok, prefix_ok,
    store_upper, technology_name_ok,
};
use crate::primitives::{Drawing, LAYER_PADS};
use crate::schematic::{GateSpec, PartDefinition, PinSpec, TechnologySpec};
use crate::units::{
    COORD_LIMIT_U, EcadPoint2D, MIL_1700_U, MIL_2000_U, WIDTH_LIMIT_U, is_schematic_angle,
    quantise_text_angle, read_back_angle_01,
};

fn caller(text: impl Into<String>) -> EcadError {
    EcadError::caller(text)
}

fn check_coord(p: EcadPoint2D, what: &str) -> Result<(), EcadError> {
    let ok = |v: i32| (-COORD_LIMIT_U..=COORD_LIMIT_U).contains(&v);
    if ok(p.x()) && ok(p.y()) {
        Ok(())
    } else {
        Err(caller(format!(
            "{what} lies outside ±{COORD_LIMIT_U} internal units"
        )))
    }
}

fn check_size(v: i32, lo: i32, hi: i32, what: &str) -> Result<(), EcadError> {
    if (lo..=hi).contains(&v) {
        Ok(())
    } else {
        Err(caller(format!("{what} must lie in {lo}..{hi}, not {v}")))
    }
}

/// Trims a description and stores line breaks as `\n`.
fn store_description(text: &str) -> String {
    text.trim().replace("\r\n", "\n").replace('\r', "\n")
}

/// The headline of a description: its first line.
fn headline_of(text: &str) -> String {
    text.lines().next().unwrap_or("").to_owned()
}

/// A bounding box in internal units, (x1, y1, x2, y2).
pub type Bounds = (i32, i32, i32, i32);

fn grow(b: Option<Bounds>, x: i32, y: i32) -> Option<Bounds> {
    Some(match b {
        None => (x, y, x, y),
        Some((a, c, d, e)) => (a.min(x), c.min(y), d.max(x), e.max(y)),
    })
}

fn drawing_bounds(d: &Drawing, mut b: Option<Bounds>) -> Option<Bounds> {
    for w in d.wires() {
        let h = w.width() / 2;
        for p in [w.start_point(), w.end_point()] {
            b = grow(b, p.x() - h, p.y() - h);
            b = grow(b, p.x() + h, p.y() + h);
        }
        if let Some(a) = w.arc() {
            let r = a.radius + h;
            b = grow(b, a.xc - r, a.yc - r);
            b = grow(b, a.xc + r, a.yc + r);
        }
    }
    for c in d.circles() {
        let r = c.radius() + c.width() / 2;
        b = grow(b, c.center().x() - r, c.center().y() - r);
        b = grow(b, c.center().x() + r, c.center().y() + r);
    }
    for r in d.rectangles() {
        b = grow(b, r.lower_left().x(), r.lower_left().y());
        b = grow(b, r.upper_right().x(), r.upper_right().y());
    }
    for t in d.texts() {
        b = grow(b, t.position().x(), t.position().y());
    }
    for s in d.poly_shapes() {
        for v in s.vertices() {
            b = grow(b, v.x(), v.y());
        }
    }
    for h in d.holes() {
        let r = h.drill() / 2;
        b = grow(b, h.center().x() - r, h.center().y() - r);
        b = grow(b, h.center().x() + r, h.center().y() + r);
    }
    b
}

// ------------------------------------------------------------------ symbols --

/// A symbol pin (§14.3).
#[derive(Clone, Debug, PartialEq)]
pub struct LibPin {
    pub(crate) name: String,
    pub(crate) position: EcadPoint2D,
    /// Direction of the pin line from the connection point towards the body.
    pub(crate) angle: i32,
    pub(crate) direction: PinDirections,
    pub(crate) function: PinFunctions,
    pub(crate) length: PinLengths,
    pub(crate) visible: PinVisibles,
    pub(crate) swap_level: i32,
}

impl LibPin {
    /// Name (the part from `@` on is not drawn).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// Connection point.
    #[must_use]
    pub fn position(&self) -> EcadPoint2D {
        self.position
    }
    /// Angle: the direction from the connection point towards the body.
    #[must_use]
    pub fn angle(&self) -> i32 {
        self.angle
    }
    /// Electrical direction.
    #[must_use]
    pub fn direction(&self) -> PinDirections {
        self.direction
    }
    /// Function (dot, clock).
    #[must_use]
    pub fn function(&self) -> PinFunctions {
        self.function
    }
    /// Length.
    #[must_use]
    pub fn length(&self) -> PinLengths {
        self.length
    }
    /// Visibility of pin and pad names.
    #[must_use]
    pub fn visible(&self) -> PinVisibles {
        self.visible
    }
    /// Swap level (0 = not swappable).
    #[must_use]
    pub fn swap_level(&self) -> i32 {
        self.swap_level
    }
    /// The inner end of the pin line.
    #[must_use]
    pub fn body_end(&self) -> EcadPoint2D {
        let len = self.length.length_units();
        let (dx, dy) = unit(self.angle);
        EcadPoint2D::create(
            self.position.x().saturating_add(dx * len),
            self.position.y().saturating_add(dy * len),
        )
    }
}

fn unit(angle: i32) -> (i32, i32) {
    match angle.rem_euclid(360) {
        90 => (0, 1),
        180 => (-1, 0),
        270 => (0, -1),
        _ => (1, 0),
    }
}

/// The settings of a pin to create (§14.3 `PinInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct PinInput {
    /// Name.
    pub name: String,
    /// Connection point.
    pub position: EcadPoint2D,
    /// Angle (0, 90, 180, 270).
    pub angle: f64,
    /// Direction (default IO).
    pub direction: PinDirections,
    /// Function (default none).
    pub function: PinFunctions,
    /// Length (default middle).
    pub length: PinLengths,
    /// Visibility (default both).
    pub visible: PinVisibles,
    /// Swap level (default 0).
    pub swap_level: i32,
}

impl PinInput {
    /// `Pins.createInput(name, position)` with the defaults.
    #[must_use]
    pub fn new(name: &str, position: EcadPoint2D) -> Self {
        Self {
            name: name.to_owned(),
            position,
            angle: 0.0,
            direction: PinDirections::IOPinDirection,
            function: PinFunctions::NonePinFunction,
            length: PinLengths::MiddlePinLength,
            visible: PinVisibles::BothPinVisible,
            swap_level: 0,
        }
    }
}

/// A library symbol (§14.2).
#[derive(Clone, Debug, PartialEq)]
pub struct Symbol {
    pub(crate) id: SymbolId,
    pub(crate) name: String,
    pub(crate) description: String,
    pub(crate) drawing: Drawing,
    pub(crate) frames: Vec<Frame>,
    pub(crate) pins: Vec<LibPin>,
    pub(crate) locally_modified: bool,
}

impl Symbol {
    /// Id.
    #[must_use]
    pub fn id(&self) -> SymbolId {
        self.id
    }
    /// Name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// Description.
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }
    /// First line of the description.
    #[must_use]
    pub fn headline(&self) -> String {
        headline_of(&self.description)
    }
    /// The drawing objects.
    #[must_use]
    pub fn drawing(&self) -> &Drawing {
        &self.drawing
    }
    /// The drawing objects, for editing.
    pub fn drawing_mut(&mut self) -> &mut Drawing {
        &mut self.drawing
    }
    /// Frames.
    #[must_use]
    pub fn frames(&self) -> &[Frame] {
        &self.frames
    }
    /// Pins.
    #[must_use]
    pub fn pins(&self) -> &[LibPin] {
        &self.pins
    }
    /// A pin by its full name (`@…` included), case-insensitive.
    #[must_use]
    pub fn pin(&self, name: &str) -> Option<&LibPin> {
        self.pins.iter().find(|p| p.name.eq_ignore_ascii_case(name))
    }
    /// Locally modified flag.
    #[must_use]
    pub fn locally_modified(&self) -> bool {
        self.locally_modified
    }
    /// The bounding box of the drawing objects and pins, relative to the origin;
    /// `None` for an empty symbol.
    #[must_use]
    pub fn area(&self) -> Option<Bounds> {
        let mut b = drawing_bounds(&self.drawing, None);
        for p in &self.pins {
            b = grow(b, p.position.x(), p.position.y());
            let e = p.body_end();
            b = grow(b, e.x(), e.y());
        }
        for f in &self.frames {
            b = grow(b, f.x1, f.y1);
            b = grow(b, f.x2, f.y2);
        }
        b
    }
}

// ----------------------------------------------------------------- packages --

/// A through-hole pad (§14.5).
#[derive(Clone, Debug, PartialEq)]
pub struct Pad {
    pub(crate) id: PadId,
    pub(crate) name: String,
    pub(crate) center: EcadPoint2D,
    pub(crate) drill: i32,
    pub(crate) diameter: i32,
    pub(crate) shape: PadShapes,
    pub(crate) angle: f64,
    pub(crate) slot_length: i32,
    pub(crate) solder_mask: ContactSolderMasks,
    pub(crate) thermals: bool,
    pub(crate) first: bool,
    pub(crate) locked: bool,
}

impl Pad {
    /// Id.
    #[must_use]
    pub fn id(&self) -> PadId {
        self.id
    }
    /// Name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// Centre.
    #[must_use]
    pub fn center(&self) -> EcadPoint2D {
        self.center
    }
    /// Drill.
    #[must_use]
    pub fn drill(&self) -> i32 {
        self.drill
    }
    /// Diameter (0 = from the annular-ring rules).
    #[must_use]
    pub fn diameter(&self) -> i32 {
        self.diameter
    }
    /// Shape.
    #[must_use]
    pub fn shape(&self) -> PadShapes {
        self.shape
    }
    /// Angle, read back to 0.1 degree.
    #[must_use]
    pub fn angle(&self) -> f64 {
        read_back_angle_01(self.angle)
    }
    /// Slot length (used by the slot shape only).
    #[must_use]
    pub fn slot_length(&self) -> i32 {
        self.slot_length
    }
    /// Solder mask mode.
    #[must_use]
    pub fn solder_mask(&self) -> ContactSolderMasks {
        self.solder_mask
    }
    /// Thermals flag.
    #[must_use]
    pub fn thermals(&self) -> bool {
        self.thermals
    }
    /// First-pad flag.
    #[must_use]
    pub fn first(&self) -> bool {
        self.first
    }
    /// Lock flag.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }
}

/// The settings of a pad to create (§14.5 `PadInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct PadInput {
    /// Name.
    pub name: String,
    /// Centre.
    pub center: EcadPoint2D,
    /// Drill.
    pub drill: i32,
    /// Diameter (default 0).
    pub diameter: i32,
    /// Shape (default round; slot excluded).
    pub shape: PadShapes,
    /// Angle (default 0).
    pub angle: f64,
    /// Slot length (default 0).
    pub slot_length: i32,
    /// Solder mask (default auto; offset refused).
    pub solder_mask: ContactSolderMasks,
    /// Thermals (default true).
    pub thermals: bool,
    /// First pad (default false).
    pub first: bool,
}

impl PadInput {
    /// `Pads.createInput(name, center, drill)` with the defaults.
    #[must_use]
    pub fn new(name: &str, center: EcadPoint2D, drill: i32) -> Self {
        Self {
            name: name.to_owned(),
            center,
            drill,
            diameter: 0,
            shape: PadShapes::RoundPadShape,
            angle: 0.0,
            slot_length: 0,
            solder_mask: ContactSolderMasks::AutoContactSolderMask,
            thermals: true,
            first: false,
        }
    }
}

/// An SMD contact (§14.6).
#[derive(Clone, Debug, PartialEq)]
pub struct Smd {
    pub(crate) id: SmdId,
    pub(crate) name: String,
    pub(crate) center: EcadPoint2D,
    pub(crate) width: i32,
    pub(crate) height: i32,
    pub(crate) angle: f64,
    pub(crate) roundness: i32,
    pub(crate) layer: usize,
    pub(crate) stop: bool,
    pub(crate) thermals: bool,
    pub(crate) cream: bool,
    pub(crate) locked: bool,
}

impl Smd {
    /// Id.
    #[must_use]
    pub fn id(&self) -> SmdId {
        self.id
    }
    /// Name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// Centre.
    #[must_use]
    pub fn center(&self) -> EcadPoint2D {
        self.center
    }
    /// Width (dx).
    #[must_use]
    pub fn width(&self) -> i32 {
        self.width
    }
    /// Height (dy).
    #[must_use]
    pub fn height(&self) -> i32 {
        self.height
    }
    /// Angle, read back to 0.1 degree.
    #[must_use]
    pub fn angle(&self) -> f64 {
        read_back_angle_01(self.angle)
    }
    /// Roundness in percent.
    #[must_use]
    pub fn roundness(&self) -> i32 {
        self.roundness
    }
    /// The corner radius: roundness / 100 × half the shorter side.
    #[must_use]
    pub fn corner_radius(&self) -> f64 {
        f64::from(self.roundness) / 100.0 * f64::from(self.width.min(self.height)) / 2.0
    }
    /// Copper layer (1 or 16).
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
    /// Solder stop flag.
    #[must_use]
    pub fn stop(&self) -> bool {
        self.stop
    }
    /// Thermals flag.
    #[must_use]
    pub fn thermals(&self) -> bool {
        self.thermals
    }
    /// Cream flag.
    #[must_use]
    pub fn cream(&self) -> bool {
        self.cream
    }
    /// The cream layer: 31 tCream on top, 32 bCream on the bottom.
    #[must_use]
    pub fn cream_layer(&self) -> usize {
        if self.layer == 1 { 31 } else { 32 }
    }
    /// Lock flag.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }
}

/// The settings of an SMD to create (§14.6 `SmdInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct SmdInput {
    /// Name.
    pub name: String,
    /// Centre.
    pub center: EcadPoint2D,
    /// Width.
    pub width: i32,
    /// Height.
    pub height: i32,
    /// Angle (default 0).
    pub angle: f64,
    /// Roundness (default 0).
    pub roundness: i32,
    /// Layer (default 1).
    pub layer: usize,
    /// Stop (default true).
    pub stop: bool,
    /// Thermals (default true).
    pub thermals: bool,
    /// Cream (default true).
    pub cream: bool,
}

impl SmdInput {
    /// `Smds.createInput(name, center, width, height)` with the defaults.
    #[must_use]
    pub fn new(name: &str, center: EcadPoint2D, width: i32, height: i32) -> Self {
        Self {
            name: name.to_owned(),
            center,
            width,
            height,
            angle: 0.0,
            roundness: 0,
            layer: 1,
            stop: true,
            thermals: true,
            cream: true,
        }
    }
}

/// A library package (footprint, §14.4).
#[derive(Clone, Debug, PartialEq)]
pub struct Package {
    pub(crate) id: PackageId,
    pub(crate) name: String,
    pub(crate) description: String,
    pub(crate) drawing: Drawing,
    pub(crate) frames: Vec<Frame>,
    pub(crate) pads: Vec<Pad>,
    pub(crate) smds: Vec<Smd>,
    pub(crate) locally_modified: bool,
}

impl Package {
    /// Id.
    #[must_use]
    pub fn id(&self) -> PackageId {
        self.id
    }
    /// Name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// Description.
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }
    /// First line of the description.
    #[must_use]
    pub fn headline(&self) -> String {
        headline_of(&self.description)
    }
    /// The drawing objects.
    #[must_use]
    pub fn drawing(&self) -> &Drawing {
        &self.drawing
    }
    /// The drawing objects, for editing.
    pub fn drawing_mut(&mut self) -> &mut Drawing {
        &mut self.drawing
    }
    /// Frames.
    #[must_use]
    pub fn frames(&self) -> &[Frame] {
        &self.frames
    }
    /// Pads.
    #[must_use]
    pub fn pads(&self) -> &[Pad] {
        &self.pads
    }
    /// SMDs.
    #[must_use]
    pub fn smds(&self) -> &[Smd] {
        &self.smds
    }
    /// A pad by name, case-insensitive.
    #[must_use]
    pub fn pad(&self, name: &str) -> Option<&Pad> {
        self.pads.iter().find(|p| p.name.eq_ignore_ascii_case(name))
    }
    /// An SMD by name, case-insensitive.
    #[must_use]
    pub fn smd(&self, name: &str) -> Option<&Smd> {
        self.smds.iter().find(|p| p.name.eq_ignore_ascii_case(name))
    }
    /// The contact names: pads then SMDs.
    #[must_use]
    pub fn contact_names(&self) -> Vec<&str> {
        self.pads
            .iter()
            .map(|p| p.name.as_str())
            .chain(self.smds.iter().map(|s| s.name.as_str()))
            .collect()
    }
    /// Whether a pad or SMD carries `name`.
    #[must_use]
    pub fn has_contact(&self, name: &str) -> bool {
        self.pad(name).is_some() || self.smd(name).is_some()
    }
    /// The bounding box of the drawing objects and contacts.
    #[must_use]
    pub fn area(&self) -> Option<Bounds> {
        let mut b = drawing_bounds(&self.drawing, None);
        for p in &self.pads {
            let r = (p.diameter.max(p.drill)) / 2;
            b = grow(b, p.center.x() - r, p.center.y() - r);
            b = grow(b, p.center.x() + r, p.center.y() + r);
        }
        for s in &self.smds {
            let (hw, hh) = (s.width / 2, s.height / 2);
            b = grow(b, s.center.x() - hw, s.center.y() - hh);
            b = grow(b, s.center.x() + hw, s.center.y() + hh);
        }
        for f in &self.frames {
            b = grow(b, f.x1, f.y1);
            b = grow(b, f.x2, f.y2);
        }
        b
    }
}

/// A 3D package (§14.11).
#[derive(Clone, Debug, PartialEq)]
pub struct Package3d {
    pub(crate) id: Package3dId,
    pub(crate) name: String,
    pub(crate) description: String,
    /// The footprints this 3D package is made for.
    pub(crate) packages: Vec<PackageId>,
}

impl Package3d {
    /// Id.
    #[must_use]
    pub fn id(&self) -> Package3dId {
        self.id
    }
    /// Name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// Description.
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }
    /// The footprints it belongs to.
    #[must_use]
    pub fn packages(&self) -> &[PackageId] {
        &self.packages
    }
}

// -------------------------------------------------------------- device sets --

/// A gate (§14.8).
#[derive(Clone, Debug, PartialEq)]
pub struct Gate {
    pub(crate) id: GateId,
    pub(crate) name: String,
    pub(crate) symbol: SymbolId,
    pub(crate) position: EcadPoint2D,
    pub(crate) add_level: GateAddLevels,
    pub(crate) swap_level: i32,
}

impl Gate {
    /// Id.
    #[must_use]
    pub fn id(&self) -> GateId {
        self.id
    }
    /// Name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// The symbol.
    #[must_use]
    pub fn symbol(&self) -> SymbolId {
        self.symbol
    }
    /// Position in the device set.
    #[must_use]
    pub fn position(&self) -> EcadPoint2D {
        self.position
    }
    /// Add level.
    #[must_use]
    pub fn add_level(&self) -> GateAddLevels {
        self.add_level
    }
    /// Swap level.
    #[must_use]
    pub fn swap_level(&self) -> i32 {
        self.swap_level
    }
}

/// The pads one gate pin connects to (§14.9 `connect`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Connect {
    /// Gate.
    pub gate: GateId,
    /// Pin name.
    pub pin: String,
    /// Pad and SMD names.
    pub pads: Vec<String>,
    /// Route mode.
    pub route: RouteConnect,
}

/// A technology (§14.10).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Technology {
    pub(crate) name: String,
}

impl Technology {
    /// Name ("" = default).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
}

/// A device (§14.9).
#[derive(Clone, Debug, PartialEq)]
pub struct Device {
    pub(crate) id: DeviceId,
    pub(crate) name: String,
    pub(crate) package: Option<PackageId>,
    pub(crate) technologies: Vec<Technology>,
    pub(crate) connects: Vec<Connect>,
    pub(crate) packages3d: Vec<Package3dId>,
}

impl Device {
    /// Id.
    #[must_use]
    pub fn id(&self) -> DeviceId {
        self.id
    }
    /// Name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// The package; `None` for a package-less device.
    #[must_use]
    pub fn package(&self) -> Option<PackageId> {
        self.package
    }
    /// Technologies.
    #[must_use]
    pub fn technologies(&self) -> &[Technology] {
        &self.technologies
    }
    /// Pin-pad connections.
    #[must_use]
    pub fn connects(&self) -> &[Connect] {
        &self.connects
    }
    /// 3D packages.
    #[must_use]
    pub fn packages3d(&self) -> &[Package3dId] {
        &self.packages3d
    }
}

/// A device set (§14.7).
#[derive(Clone, Debug, PartialEq)]
pub struct DeviceSet {
    pub(crate) id: DeviceSetId,
    pub(crate) name: String,
    pub(crate) description: String,
    pub(crate) prefix: String,
    pub(crate) user_value: bool,
    pub(crate) gates: Vec<Gate>,
    pub(crate) devices: Vec<Device>,
    pub(crate) locally_modified: bool,
}

impl DeviceSet {
    /// Id.
    #[must_use]
    pub fn id(&self) -> DeviceSetId {
        self.id
    }
    /// Name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// Description.
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }
    /// First line of the description.
    #[must_use]
    pub fn headline(&self) -> String {
        headline_of(&self.description)
    }
    /// Prefix.
    #[must_use]
    pub fn prefix(&self) -> &str {
        &self.prefix
    }
    /// Whether placed parts take a user value.
    #[must_use]
    pub fn user_value(&self) -> bool {
        self.user_value
    }
    /// Gates.
    #[must_use]
    pub fn gates(&self) -> &[Gate] {
        &self.gates
    }
    /// Devices.
    #[must_use]
    pub fn devices(&self) -> &[Device] {
        &self.devices
    }
    /// A gate by name.
    #[must_use]
    pub fn gate(&self, name: &str) -> Option<&Gate> {
        self.gates
            .iter()
            .find(|g| g.name.eq_ignore_ascii_case(name))
    }
    /// A device by name.
    #[must_use]
    pub fn device(&self, name: &str) -> Option<&Device> {
        self.devices
            .iter()
            .find(|d| d.name.eq_ignore_ascii_case(name))
    }

    /// The full device name for `device` and `technology`: the first `*` of the set
    /// name becomes the technology, the first `?` the device; without them the
    /// technology and then the device are appended.
    #[must_use]
    pub fn full_name(&self, device: &str, technology: &str) -> String {
        let mut s = self.name.clone();
        let star = s.find('*');
        let quest = s.find('?');
        match (star, quest) {
            (None, None) => {
                s.push_str(technology);
                s.push_str(device);
            }
            _ => {
                if let Some(i) = star {
                    s.replace_range(i..=i, technology);
                } else {
                    s.push_str(technology);
                }
                if let Some(i) = s.find('?') {
                    s.replace_range(i..=i, device);
                } else {
                    s.push_str(device);
                }
            }
        }
        s
    }
}

/// The area a device set without gates reports: ±2000 × ±1700 mil.
pub const EMPTY_DEVICE_SET_AREA: Bounds = (-MIL_2000_U, -MIL_1700_U, MIL_2000_U, MIL_1700_U);

// ------------------------------------------------------------------ library --

/// A library document or a library embedded in a design (§14.1).
#[derive(Clone, Debug, PartialEq)]
pub struct Library {
    pub(crate) id: LibraryId,
    pub(crate) name: String,
    pub(crate) urn: String,
    pub(crate) description: String,
    pub(crate) embedded: bool,
    pub(crate) managed: bool,
    pub(crate) layers: Layers,
    pub(crate) grid: Grid,
    pub(crate) symbols: Vec<Symbol>,
    pub(crate) packages: Vec<Package>,
    pub(crate) device_sets: Vec<DeviceSet>,
    pub(crate) packages3d: Vec<Package3d>,
    pub(crate) attributes: crate::attributes::LibraryAttributes,
}

impl Library {
    /// A new, empty library document.
    #[must_use]
    pub fn new(name: &str) -> Self {
        Self {
            id: LibraryId::fresh(),
            name: name.to_owned(),
            urn: String::new(),
            description: String::new(),
            embedded: false,
            managed: false,
            layers: Layers::new(DocumentKind::Library),
            grid: Grid::new(DocumentKind::Library),
            symbols: Vec::new(),
            packages: Vec::new(),
            device_sets: Vec::new(),
            packages3d: Vec::new(),
            attributes: crate::attributes::LibraryAttributes::default(),
        }
    }

    /// Id.
    #[must_use]
    pub fn id(&self) -> LibraryId {
        self.id
    }
    /// Name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// URN.
    #[must_use]
    pub fn urn(&self) -> &str {
        &self.urn
    }
    /// Sets the URN.
    pub fn set_urn(&mut self, urn: &str) {
        urn.clone_into(&mut self.urn);
    }
    /// Description.
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }
    /// First line of the description.
    #[must_use]
    pub fn headline(&self) -> String {
        headline_of(&self.description)
    }
    /// Sets the description.
    pub fn set_description(&mut self, text: &str) -> Result<(), EcadError> {
        self.writable()?;
        self.description = store_description(text);
        Ok(())
    }
    /// Layers.
    #[must_use]
    pub fn layers(&self) -> &Layers {
        &self.layers
    }
    /// Layers, for editing.
    pub fn layers_mut(&mut self) -> &mut Layers {
        &mut self.layers
    }
    /// Grid.
    #[must_use]
    pub fn grid(&self) -> &Grid {
        &self.grid
    }
    /// Whether the library may be edited (false for managed or embedded ones).
    #[must_use]
    pub fn editable(&self) -> bool {
        !self.managed && !self.embedded
    }
    /// Marks the library as embedded in a design (read-only).
    pub fn set_embedded(&mut self, embedded: bool) {
        self.embedded = embedded;
        for s in &mut self.symbols {
            s.drawing.set_embedded(embedded);
        }
        for p in &mut self.packages {
            p.drawing.set_embedded(embedded);
        }
    }
    /// Marks the library as managed (read-only).
    pub fn set_managed(&mut self, managed: bool) {
        self.managed = managed;
    }
    /// Whether the library is embedded in a design.
    #[must_use]
    pub fn embedded(&self) -> bool {
        self.embedded
    }
    /// Symbols.
    #[must_use]
    pub fn symbols(&self) -> &[Symbol] {
        &self.symbols
    }
    /// Packages.
    #[must_use]
    pub fn packages(&self) -> &[Package] {
        &self.packages
    }
    /// Device sets.
    #[must_use]
    pub fn device_sets(&self) -> &[DeviceSet] {
        &self.device_sets
    }
    /// 3D packages.
    #[must_use]
    pub fn packages3d(&self) -> &[Package3d] {
        &self.packages3d
    }
    /// The library-level and lower attribute values.
    #[must_use]
    pub fn attributes(&self) -> &crate::attributes::LibraryAttributes {
        &self.attributes
    }
    /// All devices of all device sets, in library order.
    #[must_use]
    pub fn devices(&self) -> Vec<(&DeviceSet, &Device)> {
        self.device_sets
            .iter()
            .flat_map(|s| s.devices.iter().map(move |d| (s, d)))
            .collect()
    }

    pub(crate) fn writable(&self) -> Result<(), EcadError> {
        if self.embedded {
            Err(caller(
                "a library embedded in a design is read-only; edit the library instead",
            ))
        } else if self.managed {
            Err(caller("this library is managed and cannot be edited"))
        } else {
            Ok(())
        }
    }

    // ------------------------------------------------------------- symbols --

    /// `Symbols.add(name, description="")`.
    pub fn add_symbol(&mut self, name: &str, description: &str) -> Result<SymbolId, EcadError> {
        self.writable()?;
        let name = self.check_kind_name(name, |l, n| l.symbol_by_name(n).is_some())?;
        let id = SymbolId::fresh();
        self.symbols.push(Symbol {
            id,
            name,
            description: store_description(description),
            drawing: Drawing::new(FrameContainer::Symbol),
            frames: Vec::new(),
            pins: Vec::new(),
            locally_modified: false,
        });
        Ok(id)
    }

    fn check_kind_name(
        &self,
        name: &str,
        taken: impl Fn(&Self, &str) -> bool,
    ) -> Result<String, EcadError> {
        if !device_set_package_symbol_name_ok(name) {
            return Err(caller(format!("{name:?} is not a valid name")));
        }
        let name = store_upper(name);
        if taken(self, &name) {
            return Err(caller(format!("the name {name} is already used")));
        }
        Ok(name)
    }

    /// A symbol by id.
    #[must_use]
    pub fn symbol(&self, id: SymbolId) -> Option<&Symbol> {
        self.symbols.iter().find(|s| s.id == id)
    }
    /// A symbol by name.
    #[must_use]
    pub fn symbol_by_name(&self, name: &str) -> Option<&Symbol> {
        self.symbols
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case(name))
    }
    /// A symbol for editing its drawing.
    pub fn symbol_mut(&mut self, id: SymbolId) -> Result<&mut Symbol, EcadError> {
        self.writable()?;
        self.symbols
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or_else(|| caller("the symbol does not exist"))
    }

    /// Renames a symbol; gates keep using it.
    pub fn rename_symbol(&mut self, id: SymbolId, name: &str) -> Result<(), EcadError> {
        self.writable()?;
        let name =
            self.check_kind_name(name, |l, n| l.symbol_by_name(n).is_some_and(|s| s.id != id))?;
        self.symbol_mut(id)?.name = name;
        Ok(())
    }

    /// Sets a symbol description.
    pub fn set_symbol_description(&mut self, id: SymbolId, text: &str) -> Result<(), EcadError> {
        self.symbol_mut(id)?.description = store_description(text);
        Ok(())
    }

    /// Deletes a symbol with its pins and drawing; fails if a gate uses it or an
    /// object is locked.
    pub fn delete_symbol(&mut self, id: SymbolId) -> Result<(), EcadError> {
        self.writable()?;
        let s = self
            .symbol(id)
            .ok_or_else(|| caller("the symbol does not exist"))?;
        if self
            .device_sets
            .iter()
            .any(|d| d.gates.iter().any(|g| g.symbol == id))
        {
            return Err(caller("a gate uses this symbol"));
        }
        if any_locked(&s.drawing) || s.frames.iter().any(|f| f.locked) {
            return Err(caller("the symbol holds a locked object"));
        }
        self.symbols.retain(|s| s.id != id);
        Ok(())
    }

    // ---------------------------------------------------------------- pins --

    fn check_pin_input(
        &self,
        sym: &Symbol,
        p: &PinInput,
        others: &[PinInput],
    ) -> Result<String, EcadError> {
        if !gate_pin_pad_smd_name_ok(&p.name) {
            return Err(caller(format!("{:?} is not a valid pin name", p.name)));
        }
        check_coord(p.position, "the position")?;
        if !is_schematic_angle(p.angle) {
            return Err(caller("a pin angle is 0, 90, 180 or 270"));
        }
        if p.swap_level < 0 {
            return Err(caller("the swap level must not be negative"));
        }
        let name = store_upper(&p.name);
        if sym.pin(&name).is_some() || others.iter().any(|o| o.name.eq_ignore_ascii_case(&name)) {
            return Err(caller(format!("the pin name {name} is already used")));
        }
        if sym.pins.iter().any(|q| q.position == p.position)
            || others.iter().any(|o| o.position == p.position)
        {
            return Err(caller("another pin already sits at this position"));
        }
        Ok(name)
    }

    /// `Pins.addByPosition(name, position, angle=0, direction=IO, length=Middle)`.
    pub fn add_pin(
        &mut self,
        symbol: SymbolId,
        name: &str,
        position: EcadPoint2D,
        angle: f64,
        direction: PinDirections,
        length: PinLengths,
    ) -> Result<(), EcadError> {
        let mut p = PinInput::new(name, position);
        p.angle = angle;
        p.direction = direction;
        p.length = length;
        self.add_pin_inputs(symbol, &[p])
    }

    /// `Pins.addByPositions(...)` / `Pins.add(input)`: all or nothing; names and
    /// positions unique among themselves and the existing pins.
    pub fn add_pin_inputs(
        &mut self,
        symbol: SymbolId,
        inputs: &[PinInput],
    ) -> Result<(), EcadError> {
        self.writable()?;
        if inputs.is_empty() {
            return Err(caller("at least one pin is required"));
        }
        let sym = self
            .symbol(symbol)
            .ok_or_else(|| caller("the symbol does not exist"))?;
        let mut names = Vec::new();
        for (i, p) in inputs.iter().enumerate() {
            names.push(self.check_pin_input(sym, p, &inputs[..i])?);
        }
        let sym = self.symbol_mut(symbol)?;
        for (p, name) in inputs.iter().zip(names) {
            sym.pins.push(LibPin {
                name,
                position: p.position,
                angle: p.angle as i32,
                direction: p.direction,
                function: p.function,
                length: p.length,
                visible: p.visible,
                swap_level: p.swap_level,
            });
        }
        Ok(())
    }

    /// Changes a pin through `edit` (name, position, angle, direction, function,
    /// length, visibility, swap level), checking the result. A new length keeps
    /// the body end fixed and moves the connection point; a new angle rotates about
    /// the connection point.
    pub fn edit_pin(
        &mut self,
        symbol: SymbolId,
        name: &str,
        edit: impl FnOnce(&mut PinInput),
    ) -> Result<(), EcadError> {
        self.writable()?;
        let sym = self
            .symbol(symbol)
            .ok_or_else(|| caller("the symbol does not exist"))?;
        let pin = sym
            .pin(name)
            .ok_or_else(|| caller("the pin does not exist"))?
            .clone();
        let mut input = PinInput {
            name: pin.name.clone(),
            position: pin.position,
            angle: f64::from(pin.angle),
            direction: pin.direction,
            function: pin.function,
            length: pin.length,
            visible: pin.visible,
            swap_level: pin.swap_level,
        };
        edit(&mut input);
        if input.length != pin.length && input.position == pin.position {
            // Keep the body end: move the connection point back along the line.
            let body = pin.body_end();
            let (dx, dy) = unit(input.angle as i32);
            let len = i64::from(input.length.length_units());
            let x = i64::from(body.x()) - i64::from(dx) * len;
            let y = i64::from(body.y()) - i64::from(dy) * len;
            let lim = i64::from(COORD_LIMIT_U);
            if x.abs() > lim || y.abs() > lim {
                return Err(caller("the moved connection point would be out of range"));
            }
            input.position = EcadPoint2D::create(x as i32, y as i32);
        }
        let mut rest = sym.clone();
        rest.pins
            .retain(|p| !p.name.eq_ignore_ascii_case(&pin.name));
        let new_name = self.check_pin_input(&rest, &input, &[])?;
        let sym = self.symbol_mut(symbol)?;
        let p = sym
            .pins
            .iter_mut()
            .find(|p| p.name.eq_ignore_ascii_case(&pin.name))
            .expect("found above");
        p.name = new_name.clone();
        p.position = input.position;
        p.angle = input.angle as i32;
        p.direction = input.direction;
        p.function = input.function;
        p.length = input.length;
        p.visible = input.visible;
        p.swap_level = input.swap_level;
        if !new_name.eq_ignore_ascii_case(&pin.name) {
            for set in &mut self.device_sets {
                let gates: Vec<GateId> = set
                    .gates
                    .iter()
                    .filter(|g| g.symbol == symbol)
                    .map(|g| g.id)
                    .collect();
                for d in &mut set.devices {
                    for c in &mut d.connects {
                        if gates.contains(&c.gate) && c.pin.eq_ignore_ascii_case(&pin.name) {
                            c.pin.clone_from(&new_name);
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// Deletes a pin; fails if a device connects it to a pad.
    pub fn delete_pin(&mut self, symbol: SymbolId, name: &str) -> Result<(), EcadError> {
        self.writable()?;
        if self.pin_connects(symbol, name).is_some() {
            return Err(caller("the pin is connected to a pad"));
        }
        let sym = self.symbol_mut(symbol)?;
        let before = sym.pins.len();
        sym.pins.retain(|p| !p.name.eq_ignore_ascii_case(name));
        if sym.pins.len() == before {
            return Err(caller("the pin does not exist"));
        }
        Ok(())
    }

    /// The pin's connection in the first device (library order) whose set has a
    /// gate using this symbol (`Pin.contacts`/`contact`/`route`).
    #[must_use]
    pub fn pin_connects(&self, symbol: SymbolId, pin: &str) -> Option<&Connect> {
        for set in &self.device_sets {
            let gates: Vec<GateId> = set
                .gates
                .iter()
                .filter(|g| g.symbol == symbol)
                .map(|g| g.id)
                .collect();
            if gates.is_empty() {
                continue;
            }
            for d in &set.devices {
                if let Some(c) = d
                    .connects
                    .iter()
                    .find(|c| gates.contains(&c.gate) && c.pin.eq_ignore_ascii_case(pin))
                {
                    return Some(c);
                }
            }
            return None;
        }
        None
    }

    // ------------------------------------------------------------ packages --

    /// `Packages.add(name, description="")`.
    pub fn add_package(&mut self, name: &str, description: &str) -> Result<PackageId, EcadError> {
        self.writable()?;
        let name = self.check_kind_name(name, |l, n| l.package_by_name(n).is_some())?;
        let id = PackageId::fresh();
        self.packages.push(Package {
            id,
            name,
            description: store_description(description),
            drawing: Drawing::new(FrameContainer::Package),
            frames: Vec::new(),
            pads: Vec::new(),
            smds: Vec::new(),
            locally_modified: false,
        });
        Ok(id)
    }

    /// A package by id.
    #[must_use]
    pub fn package(&self, id: PackageId) -> Option<&Package> {
        self.packages.iter().find(|p| p.id == id)
    }
    /// A package by name.
    #[must_use]
    pub fn package_by_name(&self, name: &str) -> Option<&Package> {
        self.packages
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case(name))
    }
    /// A package for editing.
    pub fn package_mut(&mut self, id: PackageId) -> Result<&mut Package, EcadError> {
        self.writable()?;
        self.packages
            .iter_mut()
            .find(|p| p.id == id)
            .ok_or_else(|| caller("the package does not exist"))
    }

    /// Renames a package.
    pub fn rename_package(&mut self, id: PackageId, name: &str) -> Result<(), EcadError> {
        self.writable()?;
        let name = self.check_kind_name(name, |l, n| {
            l.package_by_name(n).is_some_and(|p| p.id != id)
        })?;
        self.package_mut(id)?.name = name;
        Ok(())
    }

    /// Sets a package description.
    pub fn set_package_description(&mut self, id: PackageId, text: &str) -> Result<(), EcadError> {
        self.package_mut(id)?.description = store_description(text);
        Ok(())
    }

    /// Deletes a package; fails if a device uses it, a 3D package refers to it, or
    /// an object is locked.
    pub fn delete_package(&mut self, id: PackageId) -> Result<(), EcadError> {
        self.writable()?;
        let p = self
            .package(id)
            .ok_or_else(|| caller("the package does not exist"))?;
        if self.devices().iter().any(|(_, d)| d.package == Some(id)) {
            return Err(caller("a device uses this package"));
        }
        if self.packages3d.iter().any(|q| q.packages.contains(&id)) {
            return Err(caller("a 3D package refers to this package"));
        }
        if any_locked(&p.drawing)
            || p.pads.iter().any(|x| x.locked)
            || p.smds.iter().any(|x| x.locked)
            || p.frames.iter().any(|f| f.locked)
        {
            return Err(caller("the package holds a locked object"));
        }
        self.packages.retain(|p| p.id != id);
        Ok(())
    }

    fn contact_name(
        &self,
        pkg: &Package,
        name: &str,
        except: Option<&str>,
        others: &[&str],
    ) -> Result<String, EcadError> {
        if !gate_pin_pad_smd_name_ok(name) {
            return Err(caller(format!("{name:?} is not a valid contact name")));
        }
        let name = store_upper(name);
        let taken = pkg.contact_names().iter().any(|n| {
            n.eq_ignore_ascii_case(&name) && except.is_none_or(|e| !n.eq_ignore_ascii_case(e))
        }) || others.iter().any(|o| o.eq_ignore_ascii_case(&name));
        if taken {
            return Err(caller(format!("the contact name {name} is already used")));
        }
        Ok(name)
    }

    fn check_pad_input(
        &self,
        pkg: &Package,
        p: &PadInput,
        earlier: &[PadInput],
    ) -> Result<String, EcadError> {
        let names: Vec<&str> = earlier.iter().map(|e| e.name.as_str()).collect();
        let name = self.contact_name(pkg, &p.name, None, &names)?;
        check_coord(p.center, "the centre")?;
        check_size(p.drill, 1, WIDTH_LIMIT_U, "the drill")?;
        check_size(p.diameter, 0, WIDTH_LIMIT_U, "the diameter")?;
        if matches!(
            p.shape,
            PadShapes::SlotPadShape | PadShapes::AnnulusPadShape | PadShapes::ThermalPadShape
        ) {
            return Err(caller(
                "this pad shape cannot be chosen when creating a pad",
            ));
        }
        if p.solder_mask == ContactSolderMasks::OffsetContactSolderMask {
            return Err(caller("the offset solder mask cannot be set"));
        }
        check_size(p.slot_length, 0, WIDTH_LIMIT_U, "the slot length")?;
        if pkg.pads.iter().any(|q| q.center == p.center)
            || earlier.iter().any(|q| q.center == p.center)
        {
            return Err(caller("another pad already sits at this centre"));
        }
        Ok(name)
    }

    /// `Pads.addByCenterDrill(name, center, drill, diameter=0, shape=Round, angle=0)`.
    #[allow(clippy::too_many_arguments)] // one argument per API parameter
    pub fn add_pad(
        &mut self,
        package: PackageId,
        name: &str,
        center: EcadPoint2D,
        drill: i32,
        diameter: i32,
        shape: PadShapes,
        angle: f64,
    ) -> Result<PadId, EcadError> {
        let mut p = PadInput::new(name, center, drill);
        p.diameter = diameter;
        p.shape = shape;
        p.angle = angle;
        Ok(self.add_pad_inputs(package, &[p])?[0])
    }

    /// `Pads.addByCentersDrill` / `Pads.add(input)`: all or nothing.
    pub fn add_pad_inputs(
        &mut self,
        package: PackageId,
        inputs: &[PadInput],
    ) -> Result<Vec<PadId>, EcadError> {
        self.writable()?;
        if inputs.is_empty() {
            return Err(caller("at least one pad is required"));
        }
        if self.layers.is_locked(LAYER_PADS) {
            return Err(caller("layer 17 is locked"));
        }
        let pkg = self
            .package(package)
            .ok_or_else(|| caller("the package does not exist"))?;
        let mut names = Vec::new();
        for (i, p) in inputs.iter().enumerate() {
            names.push(self.check_pad_input(pkg, p, &inputs[..i])?);
        }
        let firsts = inputs.iter().filter(|p| p.first).count();
        if firsts > 1 {
            return Err(caller("only one pad of a package can be the first"));
        }
        let pkg = self.package_mut(package)?;
        if firsts == 1 {
            for q in &mut pkg.pads {
                q.first = false;
            }
        }
        Ok(inputs
            .iter()
            .zip(names)
            .map(|(p, name)| {
                let id = PadId::fresh();
                pkg.pads.push(Pad {
                    id,
                    name,
                    center: p.center,
                    drill: p.drill,
                    diameter: p.diameter,
                    shape: p.shape,
                    angle: quantise_text_angle(p.angle),
                    slot_length: p.slot_length,
                    solder_mask: p.solder_mask,
                    thermals: p.thermals,
                    first: p.first,
                    locked: false,
                });
                id
            })
            .collect())
    }

    /// Changes a pad through `edit`; the result is checked as a whole.
    pub fn edit_pad(
        &mut self,
        package: PackageId,
        id: PadId,
        edit: impl FnOnce(&mut Pad),
    ) -> Result<(), EcadError> {
        self.writable()?;
        let pkg = self
            .package(package)
            .ok_or_else(|| caller("the package does not exist"))?;
        let old = pkg
            .pads
            .iter()
            .find(|p| p.id == id)
            .ok_or_else(|| caller("the pad does not exist"))?;
        let mut new = old.clone();
        edit(&mut new);
        new.id = old.id;
        let moving = new.center != old.center;
        if moving && (old.locked || self.layers.is_locked(LAYER_PADS)) {
            return Err(caller("the pad is locked"));
        }
        if new.name != old.name {
            new.name = self.contact_name(pkg, &new.name, Some(&old.name), &[])?;
        }
        check_coord(new.center, "the centre")?;
        if moving
            && pkg
                .pads
                .iter()
                .any(|q| q.id != id && q.center == new.center)
        {
            return Err(caller("another pad already sits at this centre"));
        }
        check_size(new.drill, 1, WIDTH_LIMIT_U, "the drill")?;
        check_size(new.diameter, 0, WIDTH_LIMIT_U, "the diameter")?;
        if new.shape != old.shape
            && matches!(
                new.shape,
                PadShapes::AnnulusPadShape | PadShapes::ThermalPadShape
            )
        {
            return Err(caller("this pad shape cannot be set"));
        }
        if new.slot_length != old.slot_length
            && (new.slot_length <= new.drill || new.slot_length > WIDTH_LIMIT_U)
        {
            return Err(caller("the slot length must be greater than the drill"));
        }
        if new.shape == PadShapes::SlotPadShape && new.slot_length <= new.drill {
            return Err(caller(
                "a slot needs a slot length greater than the drill; set it first",
            ));
        }
        if new.solder_mask != old.solder_mask
            && new.solder_mask == ContactSolderMasks::OffsetContactSolderMask
        {
            return Err(caller("the offset solder mask cannot be set"));
        }
        new.angle = quantise_text_angle(new.angle);
        let first = new.first && !old.first;
        let pkg = self.package_mut(package)?;
        if first {
            for q in &mut pkg.pads {
                q.first = false;
            }
        }
        *pkg.pads
            .iter_mut()
            .find(|p| p.id == id)
            .expect("found above") = new;
        Ok(())
    }

    /// Deletes a pad; fails if a device connects it, it is locked or layer 17 is
    /// locked.
    pub fn delete_pad(&mut self, package: PackageId, id: PadId) -> Result<(), EcadError> {
        self.writable()?;
        let pkg = self
            .package(package)
            .ok_or_else(|| caller("the package does not exist"))?;
        let pad = pkg
            .pads
            .iter()
            .find(|p| p.id == id)
            .ok_or_else(|| caller("the pad does not exist"))?;
        if pad.locked || self.layers.is_locked(LAYER_PADS) {
            return Err(caller("the pad is locked"));
        }
        if self.contact_connected(package, &pad.name) {
            return Err(caller("the pad is connected to a pin"));
        }
        self.package_mut(package)?.pads.retain(|p| p.id != id);
        Ok(())
    }

    fn contact_connected(&self, package: PackageId, name: &str) -> bool {
        self.devices().iter().any(|(_, d)| {
            d.package == Some(package)
                && d.connects
                    .iter()
                    .any(|c| c.pads.iter().any(|p| p.eq_ignore_ascii_case(name)))
        })
    }

    fn smd_layer_ok(&self, layer: usize) -> bool {
        layer == 1 || layer == 16 || (layer == 304 && self.layers.item_by_number(304).is_some())
    }

    fn check_smd_input(
        &self,
        pkg: &Package,
        s: &SmdInput,
        earlier: &[SmdInput],
        except: Option<&Smd>,
    ) -> Result<String, EcadError> {
        let names: Vec<&str> = earlier.iter().map(|e| e.name.as_str()).collect();
        let name = match except {
            Some(old) if s.name == old.name => old.name.clone(),
            Some(old) => self.contact_name(pkg, &s.name, Some(&old.name), &names)?,
            None => self.contact_name(pkg, &s.name, None, &names)?,
        };
        check_coord(s.center, "the centre")?;
        check_size(s.width, 1, WIDTH_LIMIT_U, "the width")?;
        check_size(s.height, 1, WIDTH_LIMIT_U, "the height")?;
        check_size(s.roundness, 0, 100, "the roundness")?;
        if !self.smd_layer_ok(s.layer) {
            return Err(caller("an SMD lies on the top or bottom copper layer"));
        }
        let taken = pkg.smds.iter().any(|q| {
            except.is_none_or(|e| e.id != q.id) && q.layer == s.layer && q.center == s.center
        }) || pkg.pads.iter().any(|q| q.center == s.center)
            || earlier
                .iter()
                .any(|q| q.layer == s.layer && q.center == s.center);
        if taken {
            return Err(caller(
                "another contact already sits at this position on this layer",
            ));
        }
        Ok(name)
    }

    /// `Smds.addByCenterSize(name, center, width, height, angle=0, roundness=0,
    /// layer=1)`.
    #[allow(clippy::too_many_arguments)]
    pub fn add_smd(
        &mut self,
        package: PackageId,
        name: &str,
        center: EcadPoint2D,
        width: i32,
        height: i32,
        angle: f64,
        roundness: i32,
        layer: usize,
    ) -> Result<SmdId, EcadError> {
        let mut s = SmdInput::new(name, center, width, height);
        s.angle = angle;
        s.roundness = roundness;
        s.layer = layer;
        Ok(self.add_smd_inputs(package, &[s])?[0])
    }

    /// `Smds.addByCentersSize` / `Smds.add(input)`: all or nothing.
    pub fn add_smd_inputs(
        &mut self,
        package: PackageId,
        inputs: &[SmdInput],
    ) -> Result<Vec<SmdId>, EcadError> {
        self.writable()?;
        if inputs.is_empty() {
            return Err(caller("at least one SMD is required"));
        }
        let pkg = self
            .package(package)
            .ok_or_else(|| caller("the package does not exist"))?;
        let mut names = Vec::new();
        for (i, s) in inputs.iter().enumerate() {
            names.push(self.check_smd_input(pkg, s, &inputs[..i], None)?);
        }
        let pkg = self.package_mut(package)?;
        Ok(inputs
            .iter()
            .zip(names)
            .map(|(s, name)| {
                let id = SmdId::fresh();
                pkg.smds.push(Smd {
                    id,
                    name,
                    center: s.center,
                    width: s.width,
                    height: s.height,
                    angle: quantise_text_angle(s.angle),
                    roundness: s.roundness,
                    layer: s.layer,
                    stop: s.stop,
                    thermals: s.thermals,
                    cream: s.cream,
                    locked: false,
                });
                id
            })
            .collect())
    }

    /// Changes an SMD through `edit`. A locked SMD may change its size and flags
    /// but not move, rotate or change layer.
    pub fn edit_smd(
        &mut self,
        package: PackageId,
        id: SmdId,
        edit: impl FnOnce(&mut SmdInput),
    ) -> Result<(), EcadError> {
        self.writable()?;
        let pkg = self
            .package(package)
            .ok_or_else(|| caller("the package does not exist"))?;
        let old = pkg
            .smds
            .iter()
            .find(|s| s.id == id)
            .ok_or_else(|| caller("the SMD does not exist"))?;
        let mut input = SmdInput {
            name: old.name.clone(),
            center: old.center,
            width: old.width,
            height: old.height,
            angle: read_back_angle_01(old.angle),
            roundness: old.roundness,
            layer: old.layer,
            stop: old.stop,
            thermals: old.thermals,
            cream: old.cream,
        };
        edit(&mut input);
        let placed = input.center != old.center
            || quantise_text_angle(input.angle) != old.angle
            || input.layer != old.layer;
        if placed && (old.locked || self.layers.is_locked(old.layer)) {
            return Err(caller("the SMD is locked"));
        }
        let name = self.check_smd_input(pkg, &input, &[], Some(old))?;
        let pkg = self.package_mut(package)?;
        let s = pkg
            .smds
            .iter_mut()
            .find(|s| s.id == id)
            .expect("found above");
        s.name = name;
        s.center = input.center;
        s.width = input.width;
        s.height = input.height;
        s.angle = quantise_text_angle(input.angle);
        s.roundness = input.roundness;
        s.layer = input.layer;
        s.stop = input.stop;
        s.thermals = input.thermals;
        s.cream = input.cream;
        Ok(())
    }

    /// Sets an SMD's lock flag.
    pub fn set_smd_locked(
        &mut self,
        package: PackageId,
        id: SmdId,
        locked: bool,
    ) -> Result<(), EcadError> {
        let pkg = self.package_mut(package)?;
        pkg.smds
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or_else(|| caller("the SMD does not exist"))?
            .locked = locked;
        Ok(())
    }

    /// Sets a pad's lock flag.
    pub fn set_pad_locked(
        &mut self,
        package: PackageId,
        id: PadId,
        locked: bool,
    ) -> Result<(), EcadError> {
        let pkg = self.package_mut(package)?;
        pkg.pads
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or_else(|| caller("the pad does not exist"))?
            .locked = locked;
        Ok(())
    }

    /// Deletes an SMD; fails if locked, its layer is locked or a pin connects it.
    pub fn delete_smd(&mut self, package: PackageId, id: SmdId) -> Result<(), EcadError> {
        self.writable()?;
        let pkg = self
            .package(package)
            .ok_or_else(|| caller("the package does not exist"))?;
        let s = pkg
            .smds
            .iter()
            .find(|s| s.id == id)
            .ok_or_else(|| caller("the SMD does not exist"))?;
        if s.locked || self.layers.is_locked(s.layer) {
            return Err(caller("the SMD is locked"));
        }
        if self.contact_connected(package, &s.name) {
            return Err(caller("the SMD is connected to a pin"));
        }
        self.package_mut(package)?.smds.retain(|s| s.id != id);
        Ok(())
    }

    // --------------------------------------------------------- device sets --

    /// `DeviceSets.add(name, description="", prefix="")`: no gates, one device ""
    /// without a package and with the technology "".
    pub fn add_device_set(
        &mut self,
        name: &str,
        description: &str,
        prefix: &str,
    ) -> Result<DeviceSetId, EcadError> {
        self.writable()?;
        let name = self.check_kind_name(name, |l, n| l.device_set_by_name(n).is_some())?;
        if !prefix_ok(prefix) {
            return Err(caller(format!("{prefix:?} is not a valid prefix")));
        }
        let id = DeviceSetId::fresh();
        self.device_sets.push(DeviceSet {
            id,
            name,
            description: store_description(description),
            prefix: store_upper(prefix),
            user_value: false,
            gates: Vec::new(),
            devices: vec![Device {
                id: DeviceId::fresh(),
                name: String::new(),
                package: None,
                technologies: vec![Technology {
                    name: String::new(),
                }],
                connects: Vec::new(),
                packages3d: Vec::new(),
            }],
            locally_modified: false,
        });
        Ok(id)
    }

    /// A device set by id.
    #[must_use]
    pub fn device_set(&self, id: DeviceSetId) -> Option<&DeviceSet> {
        self.device_sets.iter().find(|s| s.id == id)
    }
    /// A device set by name.
    #[must_use]
    pub fn device_set_by_name(&self, name: &str) -> Option<&DeviceSet> {
        self.device_sets
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case(name))
    }

    fn device_set_mut(&mut self, id: DeviceSetId) -> Result<&mut DeviceSet, EcadError> {
        self.writable()?;
        self.device_sets
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or_else(|| caller("the device set does not exist"))
    }

    /// Renames a device set.
    pub fn rename_device_set(&mut self, id: DeviceSetId, name: &str) -> Result<(), EcadError> {
        self.writable()?;
        let name = self.check_kind_name(name, |l, n| {
            l.device_set_by_name(n).is_some_and(|s| s.id != id)
        })?;
        self.device_set_mut(id)?.name = name;
        Ok(())
    }

    /// Sets a device set's description.
    pub fn set_device_set_description(
        &mut self,
        id: DeviceSetId,
        text: &str,
    ) -> Result<(), EcadError> {
        self.device_set_mut(id)?.description = store_description(text);
        Ok(())
    }

    /// Sets a device set's prefix.
    pub fn set_device_set_prefix(
        &mut self,
        id: DeviceSetId,
        prefix: &str,
    ) -> Result<(), EcadError> {
        if !prefix_ok(prefix) {
            return Err(caller(format!("{prefix:?} is not a valid prefix")));
        }
        self.device_set_mut(id)?.prefix = store_upper(prefix);
        Ok(())
    }

    /// Sets whether placed parts take a user value.
    pub fn set_device_set_user_value(
        &mut self,
        id: DeviceSetId,
        on: bool,
    ) -> Result<(), EcadError> {
        self.device_set_mut(id)?.user_value = on;
        Ok(())
    }

    /// The bounds of the gates' symbols, each moved to its gate position;
    /// ±2000 × ±1700 mil for a set without gates.
    #[must_use]
    pub fn device_set_area(&self, id: DeviceSetId) -> Option<Bounds> {
        let set = self.device_set(id)?;
        let mut b: Option<Bounds> = None;
        for g in &set.gates {
            if let Some((x1, y1, x2, y2)) = self.symbol(g.symbol).and_then(Symbol::area) {
                let (gx, gy) = (g.position.x(), g.position.y());
                b = grow(b, x1.saturating_add(gx), y1.saturating_add(gy));
                b = grow(b, x2.saturating_add(gx), y2.saturating_add(gy));
            }
        }
        Some(b.unwrap_or(EMPTY_DEVICE_SET_AREA))
    }

    /// Deletes a device set with its gates, devices and technologies; symbols and
    /// packages stay.
    pub fn delete_device_set(&mut self, id: DeviceSetId) -> Result<(), EcadError> {
        self.writable()?;
        if self.device_set(id).is_none() {
            return Err(caller("the device set does not exist"));
        }
        let devices: Vec<DeviceId> = self
            .device_set(id)
            .map(|s| s.devices.iter().map(|d| d.id).collect())
            .unwrap_or_default();
        self.attributes.forget_device_set(id, &devices);
        self.device_sets.retain(|s| s.id != id);
        Ok(())
    }

    // --------------------------------------------------------------- gates --

    /// `Gates.add(name, symbol, position, addLevel=Next, swapLevel=0)`.
    pub fn add_gate(
        &mut self,
        set: DeviceSetId,
        name: &str,
        symbol: SymbolId,
        position: EcadPoint2D,
        add_level: GateAddLevels,
        swap_level: i32,
    ) -> Result<GateId, EcadError> {
        self.writable()?;
        if self.symbol(symbol).is_none() {
            return Err(caller("the symbol is not in this library"));
        }
        let s = self
            .device_set(set)
            .ok_or_else(|| caller("the device set does not exist"))?;
        let name = check_gate_name(s, name, None)?;
        check_coord(position, "the position")?;
        if swap_level < 0 {
            return Err(caller("the swap level must not be negative"));
        }
        let id = GateId::fresh();
        self.device_set_mut(set)?.gates.push(Gate {
            id,
            name,
            symbol,
            position,
            add_level,
            swap_level,
        });
        Ok(id)
    }

    /// Changes a gate's name, position, add level or swap level through `edit`.
    pub fn edit_gate(
        &mut self,
        set: DeviceSetId,
        gate: GateId,
        edit: impl FnOnce(&mut Gate),
    ) -> Result<(), EcadError> {
        self.writable()?;
        let s = self
            .device_set(set)
            .ok_or_else(|| caller("the device set does not exist"))?;
        let old = s
            .gates
            .iter()
            .find(|g| g.id == gate)
            .ok_or_else(|| caller("the gate does not exist"))?;
        let mut new = old.clone();
        edit(&mut new);
        new.id = old.id;
        new.symbol = old.symbol;
        if new.name != old.name {
            new.name = check_gate_name(s, &new.name, Some(gate))?;
        }
        check_coord(new.position, "the position")?;
        if new.swap_level < 0 {
            return Err(caller("the swap level must not be negative"));
        }
        let s = self.device_set_mut(set)?;
        *s.gates
            .iter_mut()
            .find(|g| g.id == gate)
            .expect("found above") = new;
        Ok(())
    }

    /// Deletes a gate and its pin-pad connections in every device.
    pub fn delete_gate(&mut self, set: DeviceSetId, gate: GateId) -> Result<(), EcadError> {
        let s = self.device_set_mut(set)?;
        if !s.gates.iter().any(|g| g.id == gate) {
            return Err(caller("the gate does not exist"));
        }
        s.gates.retain(|g| g.id != gate);
        for d in &mut s.devices {
            d.connects.retain(|c| c.gate != gate);
        }
        Ok(())
    }

    // ------------------------------------------------------------- devices --

    /// `Devices.add(package, name="")`. If the set has no device with a package
    /// yet, its package-less device takes the package and the name.
    pub fn add_device(
        &mut self,
        set: DeviceSetId,
        package: PackageId,
        name: &str,
    ) -> Result<DeviceId, EcadError> {
        self.writable()?;
        if self.package(package).is_none() {
            return Err(caller("the package is not in this library"));
        }
        if !device_name_ok(name) {
            return Err(caller(format!("{name:?} is not a valid device name")));
        }
        let name = store_upper(name);
        let s = self
            .device_set(set)
            .ok_or_else(|| caller("the device set does not exist"))?;
        let convert = !s.devices.iter().any(|d| d.package.is_some());
        let clash = s
            .devices
            .iter()
            .any(|d| d.name.eq_ignore_ascii_case(&name) && !(convert && d.package.is_none()));
        if clash {
            return Err(caller(format!("the device name {name} is already used")));
        }
        let s = self.device_set_mut(set)?;
        if convert && let Some(d) = s.devices.iter_mut().find(|d| d.package.is_none()) {
            d.package = Some(package);
            d.name = name;
            return Ok(d.id);
        }
        let id = DeviceId::fresh();
        s.devices.push(Device {
            id,
            name,
            package: Some(package),
            technologies: vec![Technology {
                name: String::new(),
            }],
            connects: Vec::new(),
            packages3d: Vec::new(),
        });
        Ok(id)
    }

    fn device_mut(&mut self, set: DeviceSetId, device: DeviceId) -> Result<&mut Device, EcadError> {
        self.device_set_mut(set)?
            .devices
            .iter_mut()
            .find(|d| d.id == device)
            .ok_or_else(|| caller("the device does not exist"))
    }

    /// A device by id.
    #[must_use]
    pub fn device(&self, set: DeviceSetId, device: DeviceId) -> Option<&Device> {
        self.device_set(set)?
            .devices
            .iter()
            .find(|d| d.id == device)
    }

    /// Renames a device.
    pub fn rename_device(
        &mut self,
        set: DeviceSetId,
        device: DeviceId,
        name: &str,
    ) -> Result<(), EcadError> {
        if !device_name_ok(name) {
            return Err(caller(format!("{name:?} is not a valid device name")));
        }
        let name = store_upper(name);
        let s = self
            .device_set(set)
            .ok_or_else(|| caller("the device set does not exist"))?;
        if s.devices
            .iter()
            .any(|d| d.id != device && d.name.eq_ignore_ascii_case(&name))
        {
            return Err(caller(format!("the device name {name} is already used")));
        }
        self.device_mut(set, device)?.name = name;
        Ok(())
    }

    /// `Device.connect(gate, pinName, padNames, route=All)`: replaces the pin's
    /// pads; at least one pad, unique, none connected to another pin.
    pub fn connect(
        &mut self,
        set: DeviceSetId,
        device: DeviceId,
        gate: GateId,
        pin: &str,
        pads: &[&str],
        route: RouteConnect,
    ) -> Result<(), EcadError> {
        self.writable()?;
        let s = self
            .device_set(set)
            .ok_or_else(|| caller("the device set does not exist"))?;
        let g = s
            .gates
            .iter()
            .find(|g| g.id == gate)
            .ok_or_else(|| caller("the gate is not in this device set"))?;
        let sym = self
            .symbol(g.symbol)
            .ok_or_else(|| caller("the gate's symbol is missing"))?;
        let pin_name = sym
            .pin(pin)
            .ok_or_else(|| caller(format!("the symbol has no pin {pin}")))?
            .name
            .clone();
        let d = s
            .devices
            .iter()
            .find(|d| d.id == device)
            .ok_or_else(|| caller("the device does not exist"))?;
        let pkg = d
            .package
            .and_then(|p| self.package(p))
            .ok_or_else(|| caller("a device without a package has no pads"))?;
        if pads.is_empty() {
            return Err(caller("at least one pad is required"));
        }
        let mut names: Vec<String> = Vec::new();
        for p in pads {
            let canon = pkg
                .pad(p)
                .map(|x| x.name.clone())
                .or_else(|| pkg.smd(p).map(|x| x.name.clone()))
                .ok_or_else(|| caller(format!("the package has no pad {p}")))?;
            if names.iter().any(|n| n.eq_ignore_ascii_case(&canon)) {
                return Err(caller(format!("the pad {canon} is listed twice")));
            }
            let used = d.connects.iter().any(|c| {
                !(c.gate == gate && c.pin.eq_ignore_ascii_case(&pin_name))
                    && c.pads.iter().any(|x| x.eq_ignore_ascii_case(&canon))
            });
            if used {
                return Err(caller(format!(
                    "the pad {canon} is connected to another pin"
                )));
            }
            names.push(canon);
        }
        let d = self.device_mut(set, device)?;
        d.connects
            .retain(|c| !(c.gate == gate && c.pin.eq_ignore_ascii_case(&pin_name)));
        d.connects.push(Connect {
            gate,
            pin: pin_name,
            pads: names,
            route,
        });
        Ok(())
    }

    /// `Device.disconnect(gate, pinName)`.
    pub fn disconnect(
        &mut self,
        set: DeviceSetId,
        device: DeviceId,
        gate: GateId,
        pin: &str,
    ) -> Result<(), EcadError> {
        let d = self.device_mut(set, device)?;
        d.connects
            .retain(|c| !(c.gate == gate && c.pin.eq_ignore_ascii_case(pin)));
        Ok(())
    }

    /// `Device.contactsOfPin(gate, pinName)`.
    #[must_use]
    pub fn contacts_of_pin(
        &self,
        set: DeviceSetId,
        device: DeviceId,
        gate: GateId,
        pin: &str,
    ) -> Vec<String> {
        self.device(set, device)
            .and_then(|d| {
                d.connects
                    .iter()
                    .find(|c| c.gate == gate && c.pin.eq_ignore_ascii_case(pin))
            })
            .map(|c| c.pads.clone())
            .unwrap_or_default()
    }

    /// `Device.routeOfPin(gate, pinName)`: All for an unconnected pin.
    #[must_use]
    pub fn route_of_pin(
        &self,
        set: DeviceSetId,
        device: DeviceId,
        gate: GateId,
        pin: &str,
    ) -> RouteConnect {
        self.device(set, device)
            .and_then(|d| {
                d.connects
                    .iter()
                    .find(|c| c.gate == gate && c.pin.eq_ignore_ascii_case(pin))
            })
            .map_or(RouteConnect::AllRouteConnect, |c| c.route)
    }

    /// Deletes a device; the last one leaves a package-less device behind.
    pub fn delete_device(&mut self, set: DeviceSetId, device: DeviceId) -> Result<(), EcadError> {
        self.writable()?;
        let s = self
            .device_set(set)
            .ok_or_else(|| caller("the device set does not exist"))?;
        let d = s
            .devices
            .iter()
            .find(|d| d.id == device)
            .ok_or_else(|| caller("the device does not exist"))?;
        if d.package.is_none() {
            return Err(caller("a device without a package cannot be deleted"));
        }
        let only = s.devices.len() == 1;
        self.attributes.forget_device(device);
        let s = self.device_set_mut(set)?;
        if only {
            let d = &mut s.devices[0];
            d.package = None;
            d.name.clear();
            d.technologies = vec![Technology {
                name: String::new(),
            }];
            d.connects.clear();
            d.packages3d.clear();
            d.id = DeviceId::fresh();
        } else {
            s.devices.retain(|d| d.id != device);
        }
        Ok(())
    }

    /// Attaches a 3D package to a device.
    pub fn add_device_package3d(
        &mut self,
        set: DeviceSetId,
        device: DeviceId,
        p: Package3dId,
    ) -> Result<(), EcadError> {
        if !self.packages3d.iter().any(|q| q.id == p) {
            return Err(caller("the 3D package is not in this library"));
        }
        let d = self.device_mut(set, device)?;
        if !d.packages3d.contains(&p) {
            d.packages3d.push(p);
        }
        Ok(())
    }

    // -------------------------------------------------------- technologies --

    /// `Technologies.add(name)`.
    pub fn add_technology(
        &mut self,
        set: DeviceSetId,
        device: DeviceId,
        name: &str,
    ) -> Result<(), EcadError> {
        if !technology_name_ok(name) {
            return Err(caller(format!("{name:?} is not a valid technology name")));
        }
        let name = name.to_ascii_uppercase();
        let d = self.device_mut(set, device)?;
        if d.technologies
            .iter()
            .any(|t| t.name.eq_ignore_ascii_case(&name))
        {
            return Err(caller(format!("the technology {name} already exists")));
        }
        d.technologies.push(Technology { name });
        Ok(())
    }

    /// Renames a technology.
    pub fn rename_technology(
        &mut self,
        set: DeviceSetId,
        device: DeviceId,
        old: &str,
        name: &str,
    ) -> Result<(), EcadError> {
        if !technology_name_ok(name) {
            return Err(caller(format!("{name:?} is not a valid technology name")));
        }
        let name = name.to_ascii_uppercase();
        let d = self.device_mut(set, device)?;
        if d.technologies
            .iter()
            .any(|t| t.name.eq_ignore_ascii_case(&name) && !t.name.eq_ignore_ascii_case(old))
        {
            return Err(caller(format!("the technology {name} already exists")));
        }
        let t = d
            .technologies
            .iter_mut()
            .find(|t| t.name.eq_ignore_ascii_case(old))
            .ok_or_else(|| caller("the technology does not exist"))?;
        t.name.clone_from(&name);
        self.attributes.rename_technology(device, old, &name);
        Ok(())
    }

    /// Deletes a technology; the only one cannot be deleted.
    pub fn delete_technology(
        &mut self,
        set: DeviceSetId,
        device: DeviceId,
        name: &str,
    ) -> Result<(), EcadError> {
        let d = self.device_mut(set, device)?;
        if d.technologies.len() == 1 {
            return Err(caller("the only technology cannot be deleted"));
        }
        let before = d.technologies.len();
        d.technologies
            .retain(|t| !t.name.eq_ignore_ascii_case(name));
        if d.technologies.len() == before {
            return Err(caller("the technology does not exist"));
        }
        self.attributes.forget_technology(device, name);
        Ok(())
    }

    // ----------------------------------------------------------- 3D packages --

    /// Adds a 3D package (made by the library's 3D commands; no API creator).
    pub fn insert_package3d(
        &mut self,
        name: &str,
        description: &str,
        packages: &[PackageId],
    ) -> Package3dId {
        let id = Package3dId::fresh();
        self.packages3d.push(Package3d {
            id,
            name: name.to_owned(),
            description: store_description(description),
            packages: packages.to_vec(),
        });
        id
    }

    /// Renames a 3D package.
    pub fn rename_package3d(&mut self, id: Package3dId, name: &str) -> Result<(), EcadError> {
        self.writable()?;
        if name.is_empty() {
            return Err(caller("a name is required"));
        }
        self.packages3d
            .iter_mut()
            .find(|p| p.id == id)
            .ok_or_else(|| caller("the 3D package does not exist"))?
            .name = name.to_owned();
        Ok(())
    }

    /// Deletes a 3D package; fails if a device uses it.
    pub fn delete_package3d(&mut self, id: Package3dId) -> Result<(), EcadError> {
        self.writable()?;
        if self
            .devices()
            .iter()
            .any(|(_, d)| d.packages3d.contains(&id))
        {
            return Err(caller("a device uses this 3D package"));
        }
        self.packages3d.retain(|p| p.id != id);
        Ok(())
    }

    // ------------------------------------------------------ part definition --

    /// The data the schematic places for `device` and `technology` of a device set:
    /// gates with their symbol pins in symbol coordinates (moved by the gate
    /// position as the device set draws them is not applied: instances place the
    /// symbol at its own origin), the pad names of each pin, and the full name.
    pub fn part_definition(
        &self,
        set: DeviceSetId,
        device: DeviceId,
        technology: &str,
    ) -> Result<PartDefinition, EcadError> {
        let s = self
            .device_set(set)
            .ok_or_else(|| caller("the device set does not exist"))?;
        let d = s
            .devices
            .iter()
            .find(|d| d.id == device)
            .ok_or_else(|| caller("the device does not exist"))?;
        let tech = d
            .technologies
            .iter()
            .find(|t| t.name.eq_ignore_ascii_case(technology))
            .ok_or_else(|| caller(format!("the device has no technology {technology}")))?;
        let gates = s
            .gates
            .iter()
            .map(|g| {
                let sym = self.symbol(g.symbol);
                GateSpec {
                    name: g.name.clone(),
                    add_level: g.add_level,
                    frames: sym.map(|s| s.frames.clone()).unwrap_or_default(),
                    pins: sym
                        .map(|s| {
                            s.pins
                                .iter()
                                .map(|p| PinSpec {
                                    name: p.name.clone(),
                                    x: p.position.x(),
                                    y: p.position.y(),
                                    outward: (p.angle + 180).rem_euclid(360),
                                    pad_numbers: d
                                        .connects
                                        .iter()
                                        .find(|c| {
                                            c.gate == g.id && c.pin.eq_ignore_ascii_case(&p.name)
                                        })
                                        .map(|c| c.pads.clone())
                                        .unwrap_or_default(),
                                    direction: p.direction,
                                    length: p.length,
                                })
                                .collect()
                        })
                        .unwrap_or_default(),
                }
            })
            .collect();
        let full = s.full_name(&d.name, &tech.name);
        Ok(PartDefinition {
            library: self.name.clone(),
            device_set: s.name.clone(),
            device: d.name.clone(),
            prefix: s.prefix.clone(),
            value: full,
            user_value: s.user_value,
            technology: tech.name.clone(),
            technologies: d
                .technologies
                .iter()
                .map(|t| TechnologySpec {
                    name: t.name.clone(),
                    value: None,
                })
                .collect(),
            package: d
                .package
                .and_then(|p| self.package(p))
                .map(|p| p.name.clone())
                .unwrap_or_default(),
            gates,
        })
    }
}

fn check_gate_name(
    set: &DeviceSet,
    name: &str,
    except: Option<GateId>,
) -> Result<String, EcadError> {
    if !gate_pin_pad_smd_name_ok(name) {
        return Err(caller(format!("{name:?} is not a valid gate name")));
    }
    let name = store_upper(name);
    if set
        .gates
        .iter()
        .any(|g| Some(g.id) != except && g.name.eq_ignore_ascii_case(&name))
    {
        return Err(caller(format!("the gate name {name} is already used")));
    }
    Ok(name)
}

fn any_locked(d: &Drawing) -> bool {
    d.wires().iter().any(|w| w.locked())
        || d.holes().iter().any(|h| h.locked())
        || d.splines().iter().any(|s| s.locked())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: i32, y: i32) -> EcadPoint2D {
        EcadPoint2D::create(x, y)
    }

    fn lib() -> Library {
        Library::new("test")
    }

    #[test]
    fn names_are_upper_cased_and_unique_per_kind() {
        let mut l = lib();
        let s = l.add_symbol("res", "  A resistor\r\nsecond ").unwrap();
        assert_eq!(l.symbol(s).unwrap().name(), "RES");
        assert_eq!(l.symbol(s).unwrap().description(), "A resistor\nsecond");
        assert_eq!(l.symbol(s).unwrap().headline(), "A resistor");
        assert!(l.add_symbol("Res", "").is_err());
        assert!(l.add_package("RES", "").is_ok(), "same name across kinds");
        assert!(l.add_symbol("a(b)", "").is_err());
        assert!(l.add_symbol("", "").is_err());
    }

    #[test]
    fn pins_are_unique_and_keep_the_body_end_on_length_changes() {
        let mut l = lib();
        let s = l.add_symbol("S", "").unwrap();
        l.add_pin(
            s,
            "a",
            p(0, 0),
            0.0,
            PinDirections::IOPinDirection,
            PinLengths::MiddlePinLength,
        )
        .unwrap();
        assert!(
            l.add_pin(
                s,
                "A",
                p(812_800, 0),
                0.0,
                PinDirections::IOPinDirection,
                PinLengths::MiddlePinLength
            )
            .is_err()
        );
        assert!(
            l.add_pin(
                s,
                "B",
                p(0, 0),
                0.0,
                PinDirections::IOPinDirection,
                PinLengths::MiddlePinLength
            )
            .is_err()
        );
        assert!(
            l.add_pin(
                s,
                "B",
                p(1, 0),
                45.0,
                PinDirections::IOPinDirection,
                PinLengths::MiddlePinLength
            )
            .is_err()
        );
        let body = l.symbol(s).unwrap().pin("A").unwrap().body_end();
        assert_eq!(body, p(1_625_600, 0));
        l.edit_pin(s, "A", |i| i.length = PinLengths::ShortPinLength)
            .unwrap();
        let pin = l.symbol(s).unwrap().pin("A").unwrap();
        assert_eq!(pin.body_end(), body);
        assert_eq!(pin.position(), p(812_800, 0));
        // All-or-nothing batch.
        let batch = [
            PinInput::new("C", p(0, 812_800)),
            PinInput::new("C", p(0, 1_625_600)),
        ];
        assert!(l.add_pin_inputs(s, &batch).is_err());
        assert_eq!(l.symbol(s).unwrap().pins().len(), 1);
        // The shortened pin spans from its new position to the kept body end.
        assert_eq!(
            l.symbol(s).unwrap().area(),
            Some((812_800, 0, 1_625_600, 0))
        );
    }

    #[test]
    fn pads_and_smds_share_names_and_positions_are_unique() {
        let mut l = lib();
        let pk = l.add_package("P", "").unwrap();
        l.add_pad(pk, "1", p(0, 0), 100, 0, PadShapes::RoundPadShape, 0.04)
            .unwrap();
        assert_eq!(l.package(pk).unwrap().pad("1").unwrap().angle(), 0.0);
        assert!(
            l.add_pad(pk, "2", p(0, 0), 100, 0, PadShapes::RoundPadShape, 0.0)
                .is_err(),
            "same centre"
        );
        assert!(
            l.add_pad(pk, "2", p(5, 0), 100, 0, PadShapes::SlotPadShape, 0.0)
                .is_err(),
            "no slot at creation"
        );
        assert!(
            l.add_smd(pk, "1", p(9, 9), 10, 10, 0.0, 0, 1).is_err(),
            "shared namespace"
        );
        let smd = l.add_smd(pk, "2", p(9, 9), 10, 20, 0.0, 50, 1).unwrap();
        assert!(
            l.add_smd(pk, "3", p(9, 9), 10, 10, 0.0, 0, 1).is_err(),
            "same place, same layer"
        );
        assert!(
            l.add_smd(pk, "3", p(9, 9), 10, 10, 0.0, 0, 16).is_ok(),
            "other layer"
        );
        assert!(
            l.add_smd(pk, "4", p(0, 0), 10, 10, 0.0, 0, 16).is_err(),
            "a pad blocks both layers"
        );
        assert_eq!(
            l.package(pk).unwrap().smd("2").unwrap().corner_radius(),
            2.5
        );
        assert!(l.add_smd(pk, "5", p(1, 1), 10, 10, 0.0, 0, 2).is_err());
        // Slot: set the length first.
        let pad = l.package(pk).unwrap().pad("1").unwrap().id();
        assert!(
            l.edit_pad(pk, pad, |p| p.shape = PadShapes::SlotPadShape)
                .is_err()
        );
        l.edit_pad(pk, pad, |p| p.slot_length = 200).unwrap();
        l.edit_pad(pk, pad, |p| p.shape = PadShapes::SlotPadShape)
            .unwrap();
        // One first pad per package.
        let q = l
            .add_pad(pk, "Q", p(50, 0), 100, 0, PadShapes::RoundPadShape, 0.0)
            .unwrap();
        l.edit_pad(pk, pad, |p| p.first = true).unwrap();
        l.edit_pad(pk, q, |p| p.first = true).unwrap();
        assert!(!l.package(pk).unwrap().pad("1").unwrap().first());
        // A locked SMD keeps its place but may change size.
        l.set_smd_locked(pk, smd, true).unwrap();
        assert!(l.edit_smd(pk, smd, |s| s.center = p(100, 100)).is_err());
        assert!(l.edit_smd(pk, smd, |s| s.width = 30).is_ok());
    }

    #[test]
    fn device_sets_gates_devices_and_connections() {
        let mut l = lib();
        let sym = l.add_symbol("NAND", "").unwrap();
        l.add_pin(
            sym,
            "A",
            p(0, 0),
            0.0,
            PinDirections::InPinDirection,
            PinLengths::ShortPinLength,
        )
        .unwrap();
        let pk = l.add_package("DIL14", "").unwrap();
        l.add_pad(pk, "1", p(0, 0), 100, 0, PadShapes::RoundPadShape, 0.0)
            .unwrap();
        l.add_pad(pk, "2", p(100, 0), 100, 0, PadShapes::RoundPadShape, 0.0)
            .unwrap();
        let set = l.add_device_set("74*00", "", "ic").unwrap();
        assert_eq!(l.device_set(set).unwrap().prefix(), "IC");
        assert_eq!(l.device_set(set).unwrap().devices().len(), 1);
        assert_eq!(l.device_set_area(set), Some(EMPTY_DEVICE_SET_AREA));
        let g = l
            .add_gate(set, "a", sym, p(0, 0), GateAddLevels::NextGateAddLevel, 0)
            .unwrap();
        assert!(
            l.add_gate(set, "A", sym, p(0, 0), GateAddLevels::NextGateAddLevel, 0)
                .is_err()
        );
        // The first device with a package converts the package-less one.
        let dev = l.add_device(set, pk, "n").unwrap();
        assert_eq!(l.device_set(set).unwrap().devices().len(), 1);
        l.add_technology(set, dev, "ls").unwrap();
        assert_eq!(l.device_set(set).unwrap().full_name("N", "LS"), "74LS00N");
        l.connect(set, dev, g, "a", &["1"], RouteConnect::AllRouteConnect)
            .unwrap();
        assert_eq!(l.contacts_of_pin(set, dev, g, "A"), ["1"]);
        assert!(
            l.delete_pad(pk, l.package(pk).unwrap().pad("1").unwrap().id())
                .is_err()
        );
        assert!(l.delete_pin(sym, "A").is_err());
        assert!(l.delete_symbol(sym).is_err(), "a gate uses it");
        assert!(l.delete_package(pk).is_err(), "a device uses it");
        assert_eq!(l.pin_connects(sym, "a").unwrap().pads, ["1"]);
        let def = l.part_definition(set, dev, "LS").unwrap();
        assert_eq!(def.value, "74LS00N");
        assert_eq!(def.gates[0].pins[0].pad_numbers, ["1"]);
        assert_eq!(def.gates[0].pins[0].outward, 180);
        // The only technology stays; the last device leaves a package-less one.
        l.delete_technology(set, dev, "").unwrap();
        assert!(l.delete_technology(set, dev, "LS").is_err());
        l.delete_device(set, dev).unwrap();
        let s = l.device_set(set).unwrap();
        assert_eq!(s.devices().len(), 1);
        assert!(s.devices()[0].package().is_none());
        assert!(l.delete_package(pk).is_ok());
    }

    #[test]
    fn embedded_libraries_are_read_only() {
        let mut l = lib();
        l.set_embedded(true);
        assert!(l.add_symbol("S", "").is_err());
        assert!(!l.editable());
    }
}
