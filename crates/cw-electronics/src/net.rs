//! Nets, segments, wires, junctions, labels, no-connect marks and buses (§9).
//!
//! A [`Net`] is a schematic-wide object: one name, one net class. Its presence on a
//! sheet is one or more [`Segment`]s; a segment is one connected piece and carries the
//! wires, junction dots, labels and the pin and port connections of that piece. A pin
//! is connected to the net of the segment that lists it.
//!
//! `Nets.addByPath` checks its arguments first (sheet, name, class, point count,
//! point range, repeated points), then works through the path vertex by vertex: the
//! wire of each leg is created, the thing the leg's end lands on (one pin, one net
//! wire or one port tip, in that preference) is taken in, and its name and class are
//! folded into the name plan. Any failure undoes the whole call. Name levels, lowest
//! first: nothing (a bare pin or a port), a generated `N$…` name, any other net name,
//! a supply name, the name passed to the call, a bus member name. Bus member names
//! never join a different name; a generated name never conflicts; other differing
//! names conflict: `FailOnConflict` refuses, `Merge` lets the given name win or else
//! the higher level, and refuses two names of the same level without a given name.
//! Names passed to the call are stored upper case and may not start with `N$`;
//! generated names take the lowest free number.
//!
//! While the auto-junction preference is on, a junction dot appears where three or
//! more wire ends, pins or ports of the routed net meet, and a dot at a path point left
//! with two or fewer goes. A path point landing inside a wire of the routed net splits
//! that wire there. No-connect marks live on the hidden net `NOT-CONNECTED-PINS`, one
//! segment per sheet.

use crate::bus::BusSpec;
use crate::enums::{BendStyles, Fonts, NetMergePolicies, PinDirections, TextAlignments};
use crate::error::EcadError;
use crate::ids::{
    BusDefinitionId, BusId, InstanceId, JunctionId, LabelId, ModuleId, NetId, PinId,
    PortInstanceId, SegmentId, SheetId, UnconnectMarkId, WireId,
};
use crate::names::pin_display_name;
use crate::schematic::{Schematic, check_point, find, find_mut, keyed, no_object, pos_of};
use crate::units::{
    EcadPoint2D, FORTY_MIL_U, INCH_01_U, SEVENTY_MIL_U, SIX_MIL_U, is_schematic_angle,
};

/// The name of the hidden net carrying the no-connect marks (§9.6).
pub const NO_CONNECT_NET_NAME: &str = "NOT-CONNECTED-PINS";

/// The prefix of generated net names (`N$1`, `N$2`, …).
pub const GENERATED_NET_PREFIX: &str = "N$";

/// The junction dot diameter: 40 mil (§9.4).
pub const JUNCTION_DIAMETER: i32 = FORTY_MIL_U;

/// The Names layer labels are created on (§9.5).
pub const LABEL_LAYER: usize = 95;

/// True for a generated net name (`N$…`, case-sensitive).
#[must_use]
pub fn is_generated_net_name(name: &str) -> bool {
    name.starts_with(GENERATED_NET_PREFIX)
}

/// The layer net wires are drawn on (Nets).
pub const NET_WIRE_LAYER: usize = 91;

/// The layer bus wires are drawn on (Busses).
pub const BUS_WIRE_LAYER: usize = 92;

/// The width of a wire drawn by `Nets.addByPath` / `addByPins`: 6 mil.
pub const NET_WIRE_WIDTH: i32 = SIX_MIL_U;

// ---------------------------------------------------------------- objects --

/// The line style of a wire.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum WireStyle {
    /// A solid line.
    Continuous,
    /// Long dashes.
    LongDash,
    /// Short dashes.
    ShortDash,
    /// Dashes and dots.
    DashDot,
}

/// A net or bus wire.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Wire {
    pub(crate) id: WireId,
    pub(crate) start: EcadPoint2D,
    pub(crate) end: EcadPoint2D,
    pub(crate) locked: bool,
    pub(crate) layer: usize,
    pub(crate) width: i32,
    pub(crate) curve: i32,
    pub(crate) style: WireStyle,
}

impl Wire {
    /// A straight, continuous, unlocked 6 mil wire on `layer`.
    fn new(start: EcadPoint2D, end: EcadPoint2D, layer: usize) -> Self {
        Self {
            id: WireId::fresh(),
            start,
            end,
            locked: false,
            layer,
            width: NET_WIRE_WIDTH,
            curve: 0,
            style: WireStyle::Continuous,
        }
    }

    /// The wire's id.
    #[must_use]
    pub fn id(&self) -> WireId {
        self.id
    }

    /// The layer number (91 for net wires, 92 for bus wires).
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }

    /// The width in internal units.
    #[must_use]
    pub fn width(&self) -> i32 {
        self.width
    }

    /// The arc angle in degrees; 0 for a straight wire.
    #[must_use]
    pub fn curve(&self) -> i32 {
        self.curve
    }

    /// True for a straight wire (no arc).
    #[must_use]
    pub fn is_straight(&self) -> bool {
        self.curve == 0
    }

    /// The line style.
    #[must_use]
    pub fn style(&self) -> WireStyle {
        self.style
    }

    /// Start point.
    #[must_use]
    pub fn start(&self) -> EcadPoint2D {
        self.start
    }

    /// End point.
    #[must_use]
    pub fn end(&self) -> EcadPoint2D {
        self.end
    }

    /// Whether the wire is locked.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }

    /// Length in internal units.
    #[must_use]
    pub fn length(&self) -> f64 {
        let dx = f64::from(self.end.x()) - f64::from(self.start.x());
        let dy = f64::from(self.end.y()) - f64::from(self.start.y());
        dx.hypot(dy)
    }

    fn touches_end(&self, p: EcadPoint2D) -> bool {
        self.start == p || self.end == p
    }

    /// True when `p` lies strictly inside the wire.
    fn interior(&self, p: EcadPoint2D) -> bool {
        if self.touches_end(p) {
            return false;
        }
        let (s, e) = (self.start, self.end);
        let cross = (i64::from(e.x()) - i64::from(s.x())) * (i64::from(p.y()) - i64::from(s.y()))
            - (i64::from(e.y()) - i64::from(s.y())) * (i64::from(p.x()) - i64::from(s.x()));
        cross == 0
            && p.x() >= s.x().min(e.x())
            && p.x() <= s.x().max(e.x())
            && p.y() >= s.y().min(e.y())
            && p.y() <= s.y().max(e.y())
    }
}

/// What a segment belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SegmentOwner {
    /// A net.
    Net(NetId),
    /// A bus.
    Bus(BusId),
}

/// One connected piece of a net or bus on one sheet (§9.2).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Segment {
    pub(crate) id: SegmentId,
    pub(crate) owner: SegmentOwner,
    pub(crate) sheet: SheetId,
    pub(crate) wires: Vec<WireId>,
    pub(crate) junctions: Vec<JunctionId>,
    pub(crate) labels: Vec<LabelId>,
    pub(crate) pins: Vec<PinId>,
    pub(crate) ports: Vec<PortInstanceId>,
}

impl Segment {
    fn new(owner: SegmentOwner, sheet: SheetId) -> Self {
        Self {
            id: SegmentId::fresh(),
            owner,
            sheet,
            wires: Vec::new(),
            junctions: Vec::new(),
            labels: Vec::new(),
            pins: Vec::new(),
            ports: Vec::new(),
        }
    }

    /// The segment's id.
    #[must_use]
    pub fn id(&self) -> SegmentId {
        self.id
    }

    /// The net or bus the segment belongs to.
    #[must_use]
    pub fn owner(&self) -> SegmentOwner {
        self.owner
    }

    /// The net, for a net segment.
    #[must_use]
    pub fn net(&self) -> Option<NetId> {
        match self.owner {
            SegmentOwner::Net(n) => Some(n),
            SegmentOwner::Bus(_) => None,
        }
    }

    /// The sheet.
    #[must_use]
    pub fn sheet(&self) -> SheetId {
        self.sheet
    }

    /// `Segment.wires`.
    #[must_use]
    pub fn wires(&self) -> &[WireId] {
        &self.wires
    }

    /// `Segment.junctions`.
    #[must_use]
    pub fn junctions(&self) -> &[JunctionId] {
        &self.junctions
    }

    /// `Segment.labels`.
    #[must_use]
    pub fn labels(&self) -> &[LabelId] {
        &self.labels
    }

    /// `Segment.pinRefs` (as pins).
    #[must_use]
    pub fn pins(&self) -> &[PinId] {
        &self.pins
    }

    /// `Segment.portRefs` (as port instances).
    #[must_use]
    pub fn ports(&self) -> &[PortInstanceId] {
        &self.ports
    }

    fn is_empty(&self) -> bool {
        self.wires.is_empty() && self.pins.is_empty() && self.ports.is_empty()
    }
}

/// A net (§9.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Net {
    pub(crate) id: NetId,
    pub(crate) name: String,
    pub(crate) class: usize,
}

impl Net {
    /// The net's id.
    #[must_use]
    pub fn id(&self) -> NetId {
        self.id
    }

    /// The name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The net class number.
    #[must_use]
    pub fn net_class(&self) -> usize {
        self.class
    }

    /// True for the hidden no-connect net.
    #[must_use]
    pub fn is_no_connect(&self) -> bool {
        self.name == NO_CONNECT_NET_NAME
    }
}

/// A junction dot (§9.4).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Junction {
    pub(crate) id: JunctionId,
    pub(crate) position: EcadPoint2D,
    pub(crate) segment: SegmentId,
}

impl Junction {
    /// The junction's id.
    #[must_use]
    pub fn id(&self) -> JunctionId {
        self.id
    }

    /// The position (a copy).
    #[must_use]
    pub fn position(&self) -> EcadPoint2D {
        self.position
    }

    /// The diameter: always 40 mil.
    #[must_use]
    pub fn diameter(&self) -> i32 {
        JUNCTION_DIAMETER
    }

    /// The segment carrying the dot.
    #[must_use]
    pub fn segment(&self) -> SegmentId {
        self.segment
    }
}

/// A label (§9.5): shows the name of its net or bus; it does not connect.
#[derive(Clone, Debug, PartialEq)]
pub struct Label {
    pub(crate) id: LabelId,
    pub(crate) segment: SegmentId,
    pub(crate) position: EcadPoint2D,
    pub(crate) angle: f64,
    pub(crate) mirror: bool,
    pub(crate) xref: bool,
    pub(crate) alignment: TextAlignments,
    pub(crate) size: i32,
    pub(crate) font: Fonts,
    pub(crate) ratio: i32,
    pub(crate) layer: usize,
}

impl Label {
    /// The label's id.
    #[must_use]
    pub fn id(&self) -> LabelId {
        self.id
    }

    /// The segment.
    #[must_use]
    pub fn segment(&self) -> SegmentId {
        self.segment
    }

    /// Position.
    #[must_use]
    pub fn position(&self) -> EcadPoint2D {
        self.position
    }

    /// Angle (0, 90, 180, 270).
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// Mirrored.
    #[must_use]
    pub fn mirror(&self) -> bool {
        self.mirror
    }

    /// Cross-reference label.
    #[must_use]
    pub fn xref(&self) -> bool {
        self.xref
    }

    /// Text alignment.
    #[must_use]
    pub fn alignment(&self) -> TextAlignments {
        self.alignment
    }

    /// Text size (70 mil when created).
    #[must_use]
    pub fn size(&self) -> i32 {
        self.size
    }

    /// Font.
    #[must_use]
    pub fn font(&self) -> Fonts {
        self.font
    }

    /// Stroke ratio in percent.
    #[must_use]
    pub fn ratio(&self) -> i32 {
        self.ratio
    }

    /// Layer number (95, Names).
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
}

/// A no-connect mark on a pin (§9.6).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnconnectMark {
    pub(crate) id: UnconnectMarkId,
    pub(crate) pin: PinId,
}

impl UnconnectMark {
    /// The mark's id.
    #[must_use]
    pub fn id(&self) -> UnconnectMarkId {
        self.id
    }

    /// The marked pin.
    #[must_use]
    pub fn pin(&self) -> PinId {
        self.pin
    }
}

/// A bus (§9.3).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Bus {
    pub(crate) id: BusId,
    pub(crate) name: String,
    pub(crate) definition: Option<BusDefinitionId>,
}

impl Bus {
    /// The bus's id.
    #[must_use]
    pub fn id(&self) -> BusId {
        self.id
    }

    /// The bus name (a bus specification).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The bus definition the bus follows.
    #[must_use]
    pub fn definition(&self) -> Option<BusDefinitionId> {
        self.definition
    }
}

/// A bus definition (§9.3), owned by the schematic or a module.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BusDefinition {
    pub(crate) id: BusDefinitionId,
    pub(crate) owner: Option<ModuleId>,
    pub(crate) alias: String,
    pub(crate) members: String,
}

impl BusDefinition {
    /// The definition's id.
    #[must_use]
    pub fn id(&self) -> BusDefinitionId {
        self.id
    }

    /// The owning module (`None` = schematic scope).
    #[must_use]
    pub fn owner(&self) -> Option<ModuleId> {
        self.owner
    }

    /// The alias (empty for an anonymous definition).
    #[must_use]
    pub fn alias(&self) -> &str {
        &self.alias
    }

    /// The full specification, with the alias prefix when named.
    #[must_use]
    pub fn spec(&self) -> String {
        if self.alias.is_empty() {
            self.members.clone()
        } else {
            format!("{}:{}", self.alias, self.members)
        }
    }
}

keyed!(
    Wire => WireId,
    Segment => SegmentId,
    Net => NetId,
    Junction => JunctionId,
    Label => LabelId,
    UnconnectMark => UnconnectMarkId,
    Bus => BusId,
    BusDefinition => BusDefinitionId,
);

/// The outcome of `Nets.addByPath` / `addByPins` (§9.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NetRouteResult {
    /// The resulting net.
    pub net: NetId,
    /// True when the final name did not exist before the call.
    pub created_net: bool,
    /// The new wires of the resulting net on the sheet that lie along a path leg, in
    /// storage order (pieces of path wires the path itself split included).
    pub wires: Vec<WireId>,
    /// Every junction dot of the resulting net lying on a path leg, new or old.
    pub junctions: Vec<JunctionId>,
    /// Existing wires whose end points changed, then new wires that do not lie along
    /// the path (the pieces split off existing wires).
    pub split_wires: Vec<WireId>,
    /// Names that existed before the call and are gone after it, sorted ascending
    /// (case-sensitive).
    pub merged_net_names: Vec<String>,
}

/// Name level of nothing: an empty plan, a bare non-supply pin, a port.
const LEVEL_NONE: u8 = 0;
/// Name level of a generated `N$…` name.
const LEVEL_GENERATED: u8 = 1;
/// Name level of any other net name.
const LEVEL_NAMED: u8 = 2;
/// Name level of a supply name (a net holding a supply pin, or a bare supply pin).
const LEVEL_SUPPLY: u8 = 3;
/// Name level of the name passed to the call.
const LEVEL_GIVEN: u8 = 4;
/// Name level of a bus member name (a bus touches the net's wire ends).
const LEVEL_BUS: u8 = 5;

/// What one path vertex connects to: at most one thing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Contact {
    /// Nothing connectable.
    Nothing,
    /// A segment of an existing net (through a connected pin, a net wire or a
    /// connected port tip).
    Net(NetId, SegmentId),
    /// A pin on no net, or only on the no-connect net.
    Pin(PinId),
    /// A port tip on no net.
    Port(PortInstanceId),
}

/// A name or class disagreement found while folding a contact into the plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Conflict {
    /// Two different names of the same level.
    SameLevelName,
    /// Two different names of different levels, neither of them the given name.
    Name,
    /// The given name against an existing net's name.
    RenameExisting,
    /// Two nets of the same level with different classes.
    Class,
}

/// The name and class the routed net is heading for.
#[derive(Clone, Debug, Default)]
struct NamePlan {
    name: Option<String>,
    level: u8,
    class: Option<usize>,
    first_class: Option<usize>,
    class_conflict: bool,
    /// Name and class of every net folded in, in order.
    touched: Vec<(String, usize)>,
}

impl NamePlan {
    /// Folds one contact (`level`, `name`, `class`) into the plan: hard failures for
    /// bus joins, otherwise the conflicts found. A contact of strictly higher level
    /// hands the plan its name and class.
    fn fold(
        &mut self,
        given: Option<&str>,
        level: u8,
        name: &str,
        class: Option<usize>,
        at: usize,
    ) -> Result<Vec<Conflict>, EcadError> {
        let mut found = Vec::new();
        if let Some(c) = class
            && level > LEVEL_NONE
        {
            self.touched.push((name.to_owned(), c));
        }
        if self.first_class.is_none() {
            self.first_class = class;
        }
        if level == LEVEL_NONE {
            return Ok(found);
        }
        let mine = self.name.clone().unwrap_or_default();
        if self.level > LEVEL_NONE && mine != name {
            if self.level == level {
                if level == LEVEL_BUS {
                    return Err(EcadError::caller_kind(
                        "net.bus_bus_join",
                        format!(
                            "points[{at}] would join the bus member nets {mine:?} and {name:?}"
                        ),
                    ));
                }
                if level != LEVEL_GENERATED {
                    found.push(Conflict::SameLevelName);
                    if let (Some(a), Some(b)) = (self.class, class)
                        && a != b
                    {
                        found.push(Conflict::Class);
                        self.class_conflict = true;
                    }
                }
            } else if self.level == LEVEL_BUS || level == LEVEL_BUS {
                return Err(EcadError::caller_kind(
                    "net.bus_join",
                    format!("points[{at}] would join the bus member name {mine:?} or {name:?} to another name"),
                ));
            } else if self.level == LEVEL_GENERATED || level == LEVEL_GENERATED {
                // A generated name never conflicts.
            } else if given.is_some_and(|g| g == mine || g == name) {
                found.push(Conflict::RenameExisting);
            } else {
                found.push(Conflict::Name);
            }
        }
        if level > self.level {
            self.name = Some(name.to_owned());
            self.level = level;
            self.class = class;
        }
        Ok(found)
    }
}

/// Fails on the conflicts `policy` does not resolve: `FailOnConflict` fails on the
/// first one; `Merge` only on two names of the same level without a given name.
fn settle(
    conflicts: &[Conflict],
    policy: NetMergePolicies,
    given: Option<&str>,
    at: usize,
) -> Result<(), EcadError> {
    for c in conflicts {
        let fail = policy == NetMergePolicies::FailOnConflictNetMergePolicy
            || (*c == Conflict::SameLevelName && given.is_none());
        if !fail {
            continue;
        }
        return Err(match c {
            Conflict::SameLevelName | Conflict::Name => EcadError::caller_kind(
                "net.merge_name_conflict",
                format!("points[{at}] would unite nets of different names"),
            ),
            Conflict::RenameExisting => EcadError::caller_kind(
                "net.rename_existing",
                format!("points[{at}] would give an existing net the name passed to the call"),
            ),
            Conflict::Class => EcadError::caller_kind(
                "net.merge_class_conflict",
                format!("points[{at}] would unite nets of different net classes"),
            ),
        });
    }
    Ok(())
}

/// The state of one routing call.
#[derive(Debug)]
struct Router {
    sheet: SheetId,
    policy: NetMergePolicies,
    given: Option<String>,
    plan: NamePlan,
    /// The net built so far.
    net: Option<NetId>,
    /// Its segment on the sheet: the piece being built.
    host: Option<SegmentId>,
    /// The net was created by this call and has no name yet.
    fresh: bool,
    /// The level the surviving net was taken in with.
    survivor_level: u8,
}

/// True when `p` lies on the straight segment `a`–`b`, ends included.
fn on_leg(p: EcadPoint2D, a: EcadPoint2D, b: EcadPoint2D) -> bool {
    let cross = (i64::from(b.x()) - i64::from(a.x())) * (i64::from(p.y()) - i64::from(a.y()))
        - (i64::from(b.y()) - i64::from(a.y())) * (i64::from(p.x()) - i64::from(a.x()));
    cross == 0
        && p.x() >= a.x().min(b.x())
        && p.x() <= a.x().max(b.x())
        && p.y() >= a.y().min(b.y())
        && p.y() <= a.y().max(b.y())
}

fn push_unique<T: PartialEq>(v: &mut Vec<T>, x: T) {
    if !v.contains(&x) {
        v.push(x);
    }
}

impl Schematic {
    // ------------------------------------------------------------- lookups --

    /// Every net of the schematic (`Schematic.nets`).
    #[must_use]
    pub fn nets(&self) -> &[Net] {
        &self.nets
    }

    /// The net with id `id`.
    #[must_use]
    pub fn net(&self, id: NetId) -> Option<&Net> {
        find(&self.nets, id)
    }

    /// `Nets.itemByName` (case-insensitive).
    #[must_use]
    pub fn net_by_name(&self, name: &str) -> Option<&Net> {
        self.nets.iter().find(|n| n.name.eq_ignore_ascii_case(name))
    }

    /// `Sheet.nets`: the nets with a segment on `sheet`.
    #[must_use]
    pub fn sheet_nets(&self, sheet: SheetId) -> Vec<&Net> {
        self.nets
            .iter()
            .filter(|n| {
                self.segments
                    .iter()
                    .any(|s| s.sheet == sheet && s.owner == SegmentOwner::Net(n.id))
            })
            .collect()
    }

    /// The segment with id `id`.
    #[must_use]
    pub fn segment(&self, id: SegmentId) -> Option<&Segment> {
        find(&self.segments, id)
    }

    /// `Net.segments`.
    #[must_use]
    pub fn net_segments(&self, net: NetId) -> Vec<&Segment> {
        self.segments
            .iter()
            .filter(|s| s.owner == SegmentOwner::Net(net))
            .collect()
    }

    /// `Bus.segments`.
    #[must_use]
    pub fn bus_segments(&self, bus: BusId) -> Vec<&Segment> {
        self.segments
            .iter()
            .filter(|s| s.owner == SegmentOwner::Bus(bus))
            .collect()
    }

    /// `Net.pinRefs`: every pin connected to the net.
    #[must_use]
    pub fn net_pins(&self, net: NetId) -> Vec<PinId> {
        self.net_segments(net)
            .iter()
            .flat_map(|s| s.pins.iter().copied())
            .collect()
    }

    /// `Net.portRefs`: every port instance connected to the net.
    #[must_use]
    pub fn net_ports(&self, net: NetId) -> Vec<PortInstanceId> {
        self.net_segments(net)
            .iter()
            .flat_map(|s| s.ports.iter().copied())
            .collect()
    }

    /// The wire with id `id`.
    #[must_use]
    pub fn wire(&self, id: WireId) -> Option<&Wire> {
        find(&self.wires, id)
    }

    /// `Segment.totalLength`: the sum of the segment's wire lengths.
    #[must_use]
    pub fn segment_total_length(&self, id: SegmentId) -> Option<f64> {
        let seg = self.segment(id)?;
        Some(
            seg.wires
                .iter()
                .filter_map(|w| self.wire(*w))
                .map(Wire::length)
                .sum(),
        )
    }

    /// The segment listing pin `pin`, if any.
    fn segment_of_pin(&self, pin: PinId) -> Option<&Segment> {
        self.segments.iter().find(|s| s.pins.contains(&pin))
    }

    /// `InstancePin.net`: the net the pin is connected to (the hidden no-connect net
    /// for a marked pin).
    #[must_use]
    pub fn pin_net(&self, pin: PinId) -> Option<NetId> {
        self.segment_of_pin(pin).and_then(Segment::net)
    }

    /// `InstancePin.isUnconnectMarked`.
    #[must_use]
    pub fn pin_is_unconnect_marked(&self, pin: PinId) -> bool {
        self.unconnect_marks.iter().any(|m| m.pin == pin)
    }

    /// The net of a port instance, if connected.
    #[must_use]
    pub fn port_instance_net(&self, port_instance: PortInstanceId) -> Option<NetId> {
        self.segments
            .iter()
            .find(|s| s.ports.contains(&port_instance))
            .and_then(Segment::net)
    }

    fn segment_of_wire(&self, wire: WireId) -> Option<&Segment> {
        self.segments.iter().find(|s| s.wires.contains(&wire))
    }

    fn sheet_is_module_sheet(&self, sheet: SheetId) -> bool {
        self.sheet(sheet).is_some_and(|s| s.owner.is_some())
    }

    fn no_connect_net(&self) -> Option<NetId> {
        self.nets.iter().find(|n| n.is_no_connect()).map(|n| n.id)
    }

    // ---------------------------------------------------------- net edits --

    /// `Net.name` (rw): not empty, no whitespace or `;`; another net already carrying
    /// the name (case-insensitive) refuses; the no-connect net cannot be renamed.
    pub fn set_net_name(&mut self, id: NetId, name: impl Into<String>) -> Result<(), EcadError> {
        let name = name.into();
        let net = self.net(id).ok_or_else(|| no_object("net"))?;
        if net.is_no_connect() {
            return Err(EcadError::caller("the no-connect net cannot be renamed"));
        }
        check_rename_net_name(&name)?;
        if name == NO_CONNECT_NET_NAME
            || self
                .nets
                .iter()
                .any(|n| n.id != id && n.name.eq_ignore_ascii_case(&name))
        {
            return Err(EcadError::caller(format!(
                "the net name {name:?} is already in use"
            )));
        }
        if let Some(n) = find_mut(&mut self.nets, id) {
            n.name = name;
        }
        Ok(())
    }

    /// `Net.netClass` (rw): the class must exist.
    pub fn set_net_class(&mut self, id: NetId, class: usize) -> Result<(), EcadError> {
        if self.classes.item_by_number(class).is_none() {
            return Err(EcadError::caller(format!("there is no net class {class}")));
        }
        let net = find_mut(&mut self.nets, id).ok_or_else(|| no_object("net"))?;
        net.class = class;
        Ok(())
    }

    /// `Net.deleteMe` (§9.1): removes the net from every sheet (wires, junctions,
    /// labels, pin and port connections); parts, pins and module instances remain.
    /// Refused when a wire or label is locked, a segment lies on a module sheet, or
    /// the net holds no-connect marks.
    pub fn delete_net(&mut self, id: NetId) -> Result<(), EcadError> {
        let net = self.net(id).ok_or_else(|| no_object("net"))?;
        if net.is_no_connect() {
            return Err(EcadError::caller("the net holds no-connect marks"));
        }
        let segs: Vec<SegmentId> = self.net_segments(id).iter().map(|s| s.id).collect();
        for s in &segs {
            self.check_segment_deletable(*s)?;
        }
        for s in segs {
            self.remove_segment_with_contents(s);
        }
        self.nets.retain(|n| n.id != id);
        Ok(())
    }

    /// `Segment.deleteMe` (§9.2): deletes the segment's wires, junctions, labels and
    /// connections; a net left without segments disappears. Refused for a bus
    /// segment, a segment on a module sheet, a segment holding no-connect marks, or a
    /// locked wire or label.
    pub fn delete_segment(&mut self, id: SegmentId) -> Result<(), EcadError> {
        let seg = self.segment(id).ok_or_else(|| no_object("segment"))?;
        let Some(net) = seg.net() else {
            return Err(EcadError::caller(
                "a bus segment cannot be deleted this way",
            ));
        };
        if self.net(net).is_some_and(Net::is_no_connect) {
            return Err(EcadError::caller("the segment holds no-connect marks"));
        }
        self.check_segment_deletable(id)?;
        self.remove_segment_with_contents(id);
        self.drop_nets_without_segments();
        Ok(())
    }

    fn check_segment_deletable(&self, id: SegmentId) -> Result<(), EcadError> {
        let seg = self.segment(id).ok_or_else(|| no_object("segment"))?;
        if self.sheet_is_module_sheet(seg.sheet) {
            return Err(EcadError::caller("the segment lies on a module sheet"));
        }
        if seg
            .wires
            .iter()
            .any(|w| self.wire(*w).is_some_and(Wire::locked))
        {
            return Err(EcadError::caller("a wire is locked"));
        }
        if !seg.labels.is_empty() && self.label_layer_locked() {
            return Err(EcadError::caller("a label is on the locked layer 95"));
        }
        Ok(())
    }

    fn remove_segment_with_contents(&mut self, id: SegmentId) {
        let Some(p) = pos_of(&self.segments, id) else {
            return;
        };
        let seg = self.segments.remove(p);
        self.wires.retain(|w| !seg.wires.contains(&w.id));
        self.junctions.retain(|j| j.segment != id);
        self.labels.retain(|l| l.segment != id);
    }

    fn drop_nets_without_segments(&mut self) {
        let segments = &self.segments;
        self.nets
            .retain(|n| segments.iter().any(|s| s.owner == SegmentOwner::Net(n.id)));
    }

    /// Removes pins from every segment and their no-connect marks; segments left
    /// without wires and connections go, and nets left without segments go.
    pub(crate) fn detach_pins(&mut self, pins: &[PinId]) {
        self.unconnect_marks.retain(|m| !pins.contains(&m.pin));
        for seg in &mut self.segments {
            seg.pins.retain(|p| !pins.contains(p));
        }
        self.drop_empty_segments();
    }

    /// Removes port instances from every segment (see [`detach_pins`](Self::detach_pins)).
    pub(crate) fn detach_ports(&mut self, ports: &[PortInstanceId]) {
        for seg in &mut self.segments {
            seg.ports.retain(|p| !ports.contains(p));
        }
        self.drop_empty_segments();
    }

    fn drop_empty_segments(&mut self) {
        let empty: Vec<SegmentId> = self
            .segments
            .iter()
            .filter(|s| s.is_empty())
            .map(|s| s.id)
            .collect();
        for s in empty {
            self.remove_segment_with_contents(s);
        }
        self.drop_nets_without_segments();
    }

    /// Whether a sheet holds a locked wire, or labels while layer 95 is locked.
    pub(crate) fn sheet_has_locked_net_objects(&self, sheet: SheetId) -> bool {
        self.segments.iter().filter(|s| s.sheet == sheet).any(|s| {
            s.wires
                .iter()
                .any(|w| self.wire(*w).is_some_and(Wire::locked))
                || (!s.labels.is_empty() && self.label_layer_locked())
        })
    }

    /// Removes every segment of a sheet with its contents and marks; nets left
    /// without segments go.
    pub(crate) fn purge_sheet_net_objects(&mut self, sheet: SheetId) {
        let doomed: Vec<SegmentId> = self
            .segments
            .iter()
            .filter(|s| s.sheet == sheet)
            .map(|s| s.id)
            .collect();
        let pins: Vec<PinId> = self
            .pins
            .iter()
            .filter(|p| self.instance(p.instance).is_some_and(|i| i.sheet == sheet))
            .map(|p| p.id)
            .collect();
        self.unconnect_marks.retain(|m| !pins.contains(&m.pin));
        for s in doomed {
            self.remove_segment_with_contents(s);
        }
        self.drop_nets_without_segments();
    }

    // ------------------------------------------------------------- routing --

    /// `Nets.addByPath(points, netName, netClass, mergePolicy, bendStyle)` on sheet
    /// `sheet` (§9.1).
    ///
    /// Checks, first failure wins: the sheet exists; a non-empty name passes
    /// [`validate_net_name`]; a given class number names a class with a name; at
    /// least two points; every point within ±640 000 000 (all checked before any
    /// repeat); no point equal to the one before. Legs whose ends differ in both X and
    /// Y, other than exact 45° legs, get the bend style's corner; corners are path
    /// vertices and report failures under the index of the following point.
    ///
    /// The given name is stored upper case. The path is worked through vertex by
    /// vertex: at the first vertex the contact is taken; for each later vertex the
    /// routed piece's wires are split at the leg start, the leg's wire is created
    /// (layer 91, 6 mil, straight, continuous, from the earlier point), the piece is
    /// split at the leg end, the contact there is taken and merged, the piece is split
    /// there again and a junction dot is added if needed. Finally every vertex gets a
    /// dot check that may also remove a dot. Only vertices connect, one contact each:
    /// the first pin found there (its net when connected, else the bare pin, which is
    /// refused when marked not-connected or of direction NC), else a net wire, else a
    /// port tip. Any failure undoes the whole call.
    pub fn add_by_path(
        &mut self,
        sheet: SheetId,
        points: &[EcadPoint2D],
        net_name: &str,
        net_class: Option<i32>,
        policy: NetMergePolicies,
        bend: BendStyles,
    ) -> Result<NetRouteResult, EcadError> {
        if self.sheet(sheet).is_none() {
            return Err(sheet_not_found());
        }
        let (given, class) = self.check_route_name_and_class(net_name, net_class)?;
        if points.len() < 2 {
            return Err(EcadError::caller_kind(
                "value.too_few_items",
                "points needs at least two points",
            ));
        }
        for (i, p) in points.iter().enumerate() {
            if check_point(*p).is_err() {
                return Err(EcadError::caller_kind(
                    "coord.out_of_range",
                    format!("points[{i}] is outside the ±640000000 range"),
                ));
            }
        }
        for (i, w) in points.windows(2).enumerate() {
            if w[0] == w[1] {
                return Err(EcadError::caller_kind(
                    "net.point_twice",
                    format!("points[{}] repeats the previous point", i + 1),
                ));
            }
        }
        let path = expand_path_indexed(points, bend);
        self.route_paths(sheet, &[path], &[], given, class, policy)
    }

    /// The name and class checks shared by `addByPath` and `addByPins`: the given
    /// name upper-cased (`None` when empty) and the class number.
    fn check_route_name_and_class(
        &self,
        net_name: &str,
        net_class: Option<i32>,
    ) -> Result<(Option<String>, Option<usize>), EcadError> {
        let given = if net_name.is_empty() {
            None
        } else {
            validate_net_name(net_name)?;
            Some(net_name.to_ascii_uppercase())
        };
        let class = match net_class {
            None => None,
            Some(c) => {
                let known = usize::try_from(c).ok().filter(|n| {
                    self.classes
                        .item_by_number(*n)
                        .is_some_and(|k| !k.name().is_empty())
                });
                if known.is_none() {
                    return Err(EcadError::caller_kind(
                        "net.unknown_class",
                        format!("net_class_number {c} names no net class"),
                    ));
                }
                known
            }
        };
        Ok((given, class))
    }

    /// Routes vertex paths as one net (the engine of `addByPath` and `addByPins`);
    /// each vertex carries the point index its failures report. After every path,
    /// each of its vertices gets the dot check that may also remove a dot; after all
    /// paths, `extra_dots` get the add-only check. All or nothing.
    fn route_paths(
        &mut self,
        sheet: SheetId,
        paths: &[Vec<(EcadPoint2D, usize)>],
        extra_dots: &[EcadPoint2D],
        given: Option<String>,
        given_class: Option<usize>,
        policy: NetMergePolicies,
    ) -> Result<NetRouteResult, EcadError> {
        let before = self.clone();
        let outcome = self.route_paths_in_place(
            &before,
            sheet,
            paths,
            extra_dots,
            (given, given_class),
            policy,
        );
        if outcome.is_err() {
            *self = before;
        }
        outcome
    }

    fn route_paths_in_place(
        &mut self,
        before: &Schematic,
        sheet: SheetId,
        paths: &[Vec<(EcadPoint2D, usize)>],
        extra_dots: &[EcadPoint2D],
        (given, given_class): (Option<String>, Option<usize>),
        policy: NetMergePolicies,
    ) -> Result<NetRouteResult, EcadError> {
        let mut r = Router {
            sheet,
            policy,
            given,
            plan: NamePlan::default(),
            net: None,
            host: None,
            fresh: false,
            survivor_level: LEVEL_NONE,
        };
        if let Some(g) = &r.given {
            r.plan.name = Some(g.clone());
            r.plan.level = LEVEL_GIVEN;
        }
        for path in paths {
            let Some(&(first, first_at)) = path.first() else {
                continue;
            };
            let c = self.contact_at(sheet, first, r.host, first_at)?;
            self.take_contact(&mut r, c, first_at)?;
            for w in path.windows(2) {
                let ((a, _), (b, at)) = (w[0], w[1]);
                let host = self.ensure_host(&mut r);
                self.split_host_at(host, a);
                let wire = Wire::new(a, b, NET_WIRE_LAYER);
                if let Some(seg) = find_mut(&mut self.segments, host) {
                    seg.wires.push(wire.id);
                }
                self.wires.push(wire);
                self.split_host_at(host, b);
                let c = self.contact_at(sheet, b, Some(host), at)?;
                self.take_contact(&mut r, c, at)?;
                let host = self.ensure_host(&mut r);
                self.split_host_at(host, b);
                self.check_dot(&r, b, false);
            }
            for (v, _) in path {
                self.check_dot(&r, *v, true);
            }
        }
        for v in extra_dots {
            self.check_dot(&r, *v, false);
        }
        let Some(mut net) = r.net else {
            return Err(EcadError::caller_kind(
                "net.create_failed",
                "drawing produced no net segment",
            ));
        };
        if let Some(g) = given_class
            && policy == NetMergePolicies::FailOnConflictNetMergePolicy
            && (r.plan.class_conflict || r.plan.class.is_some_and(|c| c != g))
        {
            return Err(EcadError::caller_kind(
                "net.class_differs",
                format!("net class {g} differs from the class of the connected net"),
            ));
        }
        let name = match r.plan.name.clone() {
            Some(n) => n,
            None => self.next_generated_net_name(),
        };
        // A net elsewhere already carrying the final name takes the result in.
        if let Some(other) = self
            .nets
            .iter()
            .find(|n| n.id != net && n.name == name)
            .map(|n| n.id)
        {
            self.merge_net_into(net, other);
            net = other;
        }
        let class = given_class
            .or_else(|| {
                r.plan
                    .touched
                    .iter()
                    .find(|(n, _)| *n == name)
                    .map(|(_, c)| *c)
            })
            .or(r.plan.first_class)
            .or_else(|| before.nets.iter().find(|n| n.name == name).map(|n| n.class))
            .unwrap_or(0);
        if let Some(n) = find_mut(&mut self.nets, net) {
            n.name.clone_from(&name);
            n.class = class;
        }
        Ok(self.route_result(before, sheet, net, &name, paths))
    }

    /// The contact at path vertex `v`, leaving out segment `exclude` (the piece
    /// built so far). A bare pin is refused when marked not-connected or of
    /// direction NC; `at` is the point index reported.
    fn contact_at(
        &self,
        sheet: SheetId,
        v: EcadPoint2D,
        exclude: Option<SegmentId>,
        at: usize,
    ) -> Result<Contact, EcadError> {
        let no_connect = self.no_connect_net();
        let net_contact = |seg: &Segment, net: NetId| {
            if Some(seg.id) == exclude {
                Contact::Nothing
            } else {
                Contact::Net(net, seg.id)
            }
        };
        if let Some(pin) = self
            .pins
            .iter()
            .find(|p| self.pin_sheet(p.id) == Some(sheet) && self.pin_position(p.id) == Some(v))
        {
            if let Some(seg) = self.segment_of_pin(pin.id)
                && let Some(net) = seg.net()
                && Some(net) != no_connect
            {
                return Ok(net_contact(seg, net));
            }
            if self.pin_is_unconnect_marked(pin.id) {
                return Err(EcadError::caller_kind(
                    "net.pin_has_mark",
                    format!(
                        "points[{at}] lands on pin {} marked as not connected",
                        pin.spec.name
                    ),
                ));
            }
            if pin.spec.direction == PinDirections::NCPinDirection {
                return Err(EcadError::caller_kind(
                    "net.nc_pin",
                    format!(
                        "points[{at}] lands on pin {}, which takes no connection",
                        pin.spec.name
                    ),
                ));
            }
            return Ok(Contact::Pin(pin.id));
        }
        for seg in self
            .segments
            .iter()
            .filter(|s| s.sheet == sheet && Some(s.id) != exclude)
        {
            let Some(net) = seg.net() else { continue };
            if Some(net) == no_connect {
                continue;
            }
            if seg
                .wires
                .iter()
                .filter_map(|w| self.wire(*w))
                .any(|w| w.layer == NET_WIRE_LAYER && (w.touches_end(v) || w.interior(v)))
            {
                return Ok(Contact::Net(net, seg.id));
            }
        }
        if let Some(pi) = self.port_instances.iter().find(|pi| {
            self.port_instance_sheet(pi.id) == Some(sheet)
                && self.port_instance_position(pi.id) == Some(v)
        }) {
            if let Some(seg) = self.segments.iter().find(|s| s.ports.contains(&pi.id))
                && let Some(net) = seg.net()
            {
                return Ok(net_contact(seg, net));
            }
            return Ok(Contact::Port(pi.id));
        }
        Ok(Contact::Nothing)
    }

    /// The name level of net `net` reached through its segment `seg` (§9.1): a bus
    /// touching the segment's wire ends gives the bus level when the name is one of
    /// its members (and rules out the supply level); a supply pin in the segment
    /// gives the supply level; otherwise generated or named.
    fn net_contact_level(&self, net: &Net, seg: SegmentId) -> u8 {
        let by_name = if is_generated_net_name(&net.name) {
            LEVEL_GENERATED
        } else {
            LEVEL_NAMED
        };
        let Some(s) = self.segment(seg) else {
            return by_name;
        };
        let ends: Vec<EcadPoint2D> = s
            .wires
            .iter()
            .filter_map(|w| self.wire(*w))
            .flat_map(|w| [w.start, w.end])
            .collect();
        let touching: Vec<&Bus> = self
            .busses
            .iter()
            .filter(|b| {
                self.segments
                    .iter()
                    .filter(|bs| bs.sheet == s.sheet && bs.owner == SegmentOwner::Bus(b.id))
                    .flat_map(|bs| bs.wires.iter().filter_map(|w| self.wire(*w)))
                    .any(|w| ends.iter().any(|p| w.touches_end(*p) || w.interior(*p)))
            })
            .collect();
        if !touching.is_empty() {
            let member = touching.iter().any(|b| {
                BusSpec::parse(&b.name).is_ok_and(|spec| spec.nets().contains(&net.name))
            });
            return if member { LEVEL_BUS } else { by_name };
        }
        let supply = s.pins.iter().any(|p| {
            self.pin(*p)
                .is_some_and(|p| p.spec.direction == PinDirections::SupPinDirection)
        });
        if supply { LEVEL_SUPPLY } else { by_name }
    }

    /// Takes the contact of one vertex in: folds its name and class into the plan,
    /// settles conflicts, then joins its net, pin or port to the routed piece.
    fn take_contact(&mut self, r: &mut Router, c: Contact, at: usize) -> Result<(), EcadError> {
        match c {
            Contact::Nothing => {}
            Contact::Pin(pin) => {
                let supply = self
                    .pin(pin)
                    .filter(|p| p.spec.direction == PinDirections::SupPinDirection)
                    .map(|p| pin_display_name(&p.spec.name).to_owned());
                let (level, name) = match supply {
                    Some(n) => (LEVEL_SUPPLY, n),
                    None => (LEVEL_NONE, String::new()),
                };
                let found = r.plan.fold(r.given.as_deref(), level, &name, None, at)?;
                settle(&found, r.policy, r.given.as_deref(), at)?;
                let host = self.ensure_host(r);
                if let Some(seg) = find_mut(&mut self.segments, host) {
                    push_unique(&mut seg.pins, pin);
                }
            }
            Contact::Port(port) => {
                let host = self.ensure_host(r);
                if let Some(seg) = find_mut(&mut self.segments, host) {
                    push_unique(&mut seg.ports, port);
                }
            }
            Contact::Net(net, seg) => {
                let Some(n) = self.net(net) else {
                    return Ok(());
                };
                let level = self.net_contact_level(n, seg);
                let (name, class) = (n.name.clone(), n.class);
                let found = r
                    .plan
                    .fold(r.given.as_deref(), level, &name, Some(class), at)?;
                settle(&found, r.policy, r.given.as_deref(), at)?;
                self.join_contact_net(r, net, seg, level);
            }
        }
        Ok(())
    }

    /// Joins net `net` (segment `seg`) to the routed piece. The first net touched
    /// survives when a name was given; otherwise a later net survives only with a
    /// strictly higher level.
    fn join_contact_net(&mut self, r: &mut Router, net: NetId, seg: SegmentId, level: u8) {
        let (Some(cur), Some(host)) = (r.net, r.host) else {
            r.net = Some(net);
            r.host = Some(seg);
            r.fresh = false;
            r.survivor_level = level;
            return;
        };
        if net != cur {
            let keep_cur = !r.fresh && (r.given.is_some() || level <= r.survivor_level);
            if keep_cur {
                self.merge_net_into(net, cur);
            } else {
                self.merge_net_into(cur, net);
                r.net = Some(net);
                r.fresh = false;
                r.survivor_level = level;
            }
        }
        self.absorb_segment(host, seg);
    }

    /// The routed piece, created with a new nameless net when nothing exists yet.
    fn ensure_host(&mut self, r: &mut Router) -> SegmentId {
        if let Some(h) = r.host {
            return h;
        }
        let net = Net {
            id: NetId::fresh(),
            name: String::new(),
            class: 0,
        };
        let id = net.id;
        self.nets.push(net);
        let seg = Segment::new(SegmentOwner::Net(id), r.sheet);
        let sid = seg.id;
        self.segments.push(seg);
        r.net = Some(id);
        r.host = Some(sid);
        r.fresh = true;
        sid
    }

    /// Moves every segment of net `from` to net `into` and removes `from`.
    fn merge_net_into(&mut self, from: NetId, into: NetId) {
        if from == into {
            return;
        }
        for seg in &mut self.segments {
            if seg.owner == SegmentOwner::Net(from) {
                seg.owner = SegmentOwner::Net(into);
            }
        }
        self.nets.retain(|n| n.id != from);
    }

    /// Splits every wire of segment `host` that `p` lies strictly inside.
    fn split_host_at(&mut self, host: SegmentId, p: EcadPoint2D) {
        let Some(seg) = self.segment(host) else {
            return;
        };
        let inside: Vec<WireId> = seg
            .wires
            .iter()
            .copied()
            .filter(|w| self.wire(*w).is_some_and(|w| w.interior(p)))
            .collect();
        for w in inside {
            if let Some(piece) = self.split_wire(w, p)
                && let Some(s) = find_mut(&mut self.segments, host)
            {
                s.wires.push(piece);
            }
        }
    }

    /// Wire ends, pins and ports of net `net` on `sheet` meeting at `p`, counted up
    /// to 3.
    fn connections_at(&self, net: NetId, sheet: SheetId, p: EcadPoint2D) -> usize {
        let mut n = 0;
        for s in self
            .segments
            .iter()
            .filter(|s| s.sheet == sheet && s.owner == SegmentOwner::Net(net))
        {
            for w in s.wires.iter().filter_map(|w| self.wire(*w)) {
                n += usize::from(w.start == p) + usize::from(w.end == p);
            }
            n += s
                .pins
                .iter()
                .filter(|x| self.pin_position(**x) == Some(p))
                .count();
            n += s
                .ports
                .iter()
                .filter(|x| self.port_instance_position(**x) == Some(p))
                .count();
            if n >= 3 {
                return 3;
            }
        }
        n
    }

    /// The junction dot check at `p` (auto-junction preference on): a dot is added
    /// where three or more connections of the routed net meet; with `remove`, a dot
    /// of the net there with two or fewer goes.
    fn check_dot(&mut self, r: &Router, p: EcadPoint2D, remove: bool) {
        if !self.auto_junction {
            return;
        }
        let (Some(net), Some(host)) = (r.net, r.host) else {
            return;
        };
        let count = self.connections_at(net, r.sheet, p);
        let existing = self
            .junctions
            .iter()
            .find(|j| {
                j.position == p
                    && self
                        .segment(j.segment)
                        .is_some_and(|s| s.sheet == r.sheet && s.owner == SegmentOwner::Net(net))
            })
            .map(|j| (j.id, j.segment));
        match existing {
            None if count >= 3 => {
                self.insert_junction(host, p);
            }
            Some((j, seg)) if remove && count <= 2 => {
                self.junctions.retain(|x| x.id != j);
                if let Some(s) = find_mut(&mut self.segments, seg) {
                    s.junctions.retain(|x| *x != j);
                }
            }
            _ => {}
        }
    }

    /// The result lists of a routing call (§9.1).
    fn route_result(
        &self,
        before: &Schematic,
        sheet: SheetId,
        net: NetId,
        name: &str,
        paths: &[Vec<(EcadPoint2D, usize)>],
    ) -> NetRouteResult {
        let legs: Vec<(EcadPoint2D, EcadPoint2D)> = paths
            .iter()
            .flat_map(|p| p.windows(2).map(|w| (w[0].0, w[1].0)))
            .collect();
        let on_path = |q: EcadPoint2D| legs.iter().any(|(a, b)| on_leg(q, *a, *b));
        let along = |w: &Wire| {
            legs.iter()
                .any(|(a, b)| on_leg(w.start, *a, *b) && on_leg(w.end, *a, *b))
        };
        let segs: Vec<&Segment> = self
            .segments
            .iter()
            .filter(|s| s.sheet == sheet && s.owner == SegmentOwner::Net(net))
            .collect();
        let mut wires = Vec::new();
        let mut split_wires = Vec::new();
        for w in &self.wires {
            if !segs.iter().any(|s| s.wires.contains(&w.id)) {
                continue;
            }
            match find(&before.wires, w.id) {
                Some(old) => {
                    if old.start != w.start || old.end != w.end {
                        split_wires.push(w.id);
                    }
                }
                None if along(w) => wires.push(w.id),
                None => split_wires.push(w.id),
            }
        }
        let junctions = self
            .junctions
            .iter()
            .filter(|j| segs.iter().any(|s| s.id == j.segment) && on_path(j.position))
            .map(|j| j.id)
            .collect();
        let mut merged_net_names: Vec<String> = before
            .nets
            .iter()
            .filter(|b| !self.nets.iter().any(|n| n.name == b.name))
            .map(|b| b.name.clone())
            .collect();
        merged_net_names.sort();
        merged_net_names.dedup();
        NetRouteResult {
            net,
            created_net: !before.nets.iter().any(|n| n.name == name),
            wires,
            junctions,
            split_wires,
            merged_net_names,
        }
    }

    /// The lowest positive `k` no net name `N$k` uses.
    fn next_generated_net_name(&self) -> String {
        let used: Vec<u64> = self
            .nets
            .iter()
            .filter_map(|n| n.name.strip_prefix(GENERATED_NET_PREFIX))
            .filter(|d| !d.is_empty() && d.bytes().all(|b| b.is_ascii_digit()))
            .filter_map(|d| d.parse().ok())
            .collect();
        let k = (1u64..).find(|k| !used.contains(k)).unwrap_or(1);
        format!("{GENERATED_NET_PREFIX}{k}")
    }

    /// Moves everything of segment `from` into `into` and removes `from`.
    fn absorb_segment(&mut self, into: SegmentId, from: SegmentId) {
        if into == from {
            return;
        }
        let Some(p) = pos_of(&self.segments, from) else {
            return;
        };
        let src = self.segments.remove(p);
        for j in &mut self.junctions {
            if j.segment == from {
                j.segment = into;
            }
        }
        for l in &mut self.labels {
            if l.segment == from {
                l.segment = into;
            }
        }
        if let Some(dst) = find_mut(&mut self.segments, into) {
            dst.wires.extend(src.wires);
            dst.junctions.extend(src.junctions);
            dst.labels.extend(src.labels);
            for p in src.pins {
                push_unique(&mut dst.pins, p);
            }
            for p in src.ports {
                push_unique(&mut dst.ports, p);
            }
        }
    }

    /// Splits wire `w` at interior point `p`: the wire keeps its start, a new wire
    /// runs from `p` to the old end. Returns the new piece.
    fn split_wire(&mut self, w: WireId, p: EcadPoint2D) -> Option<WireId> {
        let wire = find_mut(&mut self.wires, w)?;
        if !wire.interior(p) {
            // An earlier split at another point moved the end; split the piece that
            // now holds `p`.
            let holder = self
                .wires
                .iter()
                .find(|x| x.interior(p) && self.segment_of_wire(x.id) == self.segment_of_wire(w))
                .map(|x| x.id)?;
            return self.split_wire(holder, p);
        }
        let end = wire.end;
        wire.end = p;
        let piece = Wire {
            id: WireId::fresh(),
            start: p,
            end,
            ..wire.clone()
        };
        let id = piece.id;
        self.wires.push(piece);
        Some(id)
    }

    /// Number of wire ends, pins and ports of segment `seg` meeting at `p`.
    fn ends_at(&self, seg: SegmentId, p: EcadPoint2D) -> usize {
        let Some(s) = self.segment(seg) else { return 0 };
        let wires = s
            .wires
            .iter()
            .filter_map(|w| self.wire(*w))
            .map(|w| usize::from(w.start == p) + usize::from(w.end == p))
            .sum::<usize>();
        let pins = s
            .pins
            .iter()
            .filter(|x| self.pin_position(**x) == Some(p))
            .count();
        let ports = s
            .ports
            .iter()
            .filter(|x| self.port_instance_position(**x) == Some(p))
            .count();
        wires + pins + ports
    }

    fn insert_junction(&mut self, seg: SegmentId, p: EcadPoint2D) -> JunctionId {
        let j = Junction {
            id: JunctionId::fresh(),
            position: p,
            segment: seg,
        };
        let id = j.id;
        self.junctions.push(j);
        if let Some(s) = find_mut(&mut self.segments, seg) {
            s.junctions.push(id);
        }
        id
    }

    // ----------------------------------------------------------- junctions --

    /// Every junction.
    #[must_use]
    pub fn junctions(&self) -> &[Junction] {
        &self.junctions
    }

    /// The junction with id `id`.
    #[must_use]
    pub fn junction(&self, id: JunctionId) -> Option<&Junction> {
        find(&self.junctions, id)
    }

    /// `Junction.net`.
    #[must_use]
    pub fn junction_net(&self, id: JunctionId) -> Option<NetId> {
        self.junction(id)
            .and_then(|j| self.segment(j.segment))
            .and_then(Segment::net)
    }

    /// `Sheet.junctions`.
    #[must_use]
    pub fn sheet_junctions(&self, sheet: SheetId) -> Vec<&Junction> {
        self.junctions
            .iter()
            .filter(|j| self.segment(j.segment).is_some_and(|s| s.sheet == sheet))
            .collect()
    }

    /// `Junctions.itemByPosition` on a sheet: exact match, the first one found.
    #[must_use]
    pub fn junction_at(&self, sheet: SheetId, p: EcadPoint2D) -> Option<&Junction> {
        self.sheet_junctions(sheet)
            .into_iter()
            .find(|j| j.position == p)
    }

    /// `Junctions.addByPosition(position)` on sheet `sheet` (§9.4): the point must lie
    /// on a net wire (an end or inside; bus wires do not count). A wire passing
    /// through is split there; segments of the net meeting there become one.
    /// Refused when no net wire lies there, a dot is already there, an unconnected
    /// pin lies there, or two or more different nets meet there.
    pub fn add_junction(
        &mut self,
        sheet: SheetId,
        p: EcadPoint2D,
    ) -> Result<JunctionId, EcadError> {
        if self.sheet(sheet).is_none() {
            return Err(no_object("sheet"));
        }
        check_point(p)?;
        if self.junction_at(sheet, p).is_some() {
            return Err(EcadError::caller("a junction already lies there"));
        }
        let mut segs: Vec<SegmentId> = Vec::new();
        let mut splits: Vec<WireId> = Vec::new();
        let mut nets: Vec<NetId> = Vec::new();
        for seg in self.segments.iter().filter(|s| s.sheet == sheet) {
            let Some(net) = seg.net() else { continue };
            for w in seg.wires.iter().filter_map(|w| self.wire(*w)) {
                if w.touches_end(p) || w.interior(p) {
                    push_unique(&mut segs, seg.id);
                    push_unique(&mut nets, net);
                    if w.interior(p) {
                        splits.push(w.id);
                    }
                }
            }
        }
        if segs.is_empty() {
            return Err(EcadError::caller("no net wire lies there"));
        }
        for pin in self
            .pins
            .iter()
            .filter(|x| self.pin_sheet(x.id) == Some(sheet))
        {
            if self.pin_position(pin.id) == Some(p) {
                match self.pin_net(pin.id) {
                    Some(n) => push_unique(&mut nets, n),
                    None => {
                        return Err(EcadError::caller("an unconnected pin lies there"));
                    }
                }
            }
        }
        for pi in self.port_instances.iter() {
            if self.port_instance_sheet(pi.id) == Some(sheet)
                && self.port_instance_position(pi.id) == Some(p)
                && let Some(n) = self.port_instance_net(pi.id)
            {
                push_unique(&mut nets, n);
            }
        }
        if nets.len() > 1 {
            return Err(EcadError::caller("different nets meet there"));
        }
        let host = segs[0];
        for s in segs.iter().skip(1) {
            self.absorb_segment(host, *s);
        }
        for w in splits {
            if let Some(piece) = self.split_wire(w, p)
                && let Some(seg) = find_mut(&mut self.segments, host)
            {
                seg.wires.push(piece);
            }
        }
        Ok(self.insert_junction(host, p))
    }

    /// `Junctions.addByPositions(positions)` (§9.4): at least one position, no
    /// duplicates; all or nothing.
    pub fn add_junctions(
        &mut self,
        sheet: SheetId,
        positions: &[EcadPoint2D],
    ) -> Result<Vec<JunctionId>, EcadError> {
        if positions.is_empty() {
            return Err(EcadError::caller("at least one position is needed"));
        }
        for (i, p) in positions.iter().enumerate() {
            if positions[..i].contains(p) {
                return Err(EcadError::caller(format!(
                    "positions[{i}] repeats an earlier position"
                )));
            }
        }
        let snapshot = self.clone();
        let mut out = Vec::with_capacity(positions.len());
        for (i, p) in positions.iter().enumerate() {
            match self.add_junction(sheet, *p) {
                Ok(j) => out.push(j),
                Err(e) => {
                    *self = snapshot;
                    return Err(EcadError::caller(format!("positions[{i}]: {}", e.text())));
                }
            }
        }
        Ok(out)
    }

    /// `Junction.deleteMe` (§9.4): removes the dot; when exactly two collinear wires
    /// of the segment meet there with nothing else, they are joined into one.
    /// Refused on a module sheet or when the segment holds no wire.
    pub fn delete_junction(&mut self, id: JunctionId) -> Result<(), EcadError> {
        let j = self.junction(id).ok_or_else(|| no_object("junction"))?;
        let (seg_id, p) = (j.segment, j.position);
        let seg = self.segment(seg_id).ok_or_else(|| no_object("segment"))?;
        if self.sheet_is_module_sheet(seg.sheet) {
            return Err(EcadError::caller("the junction lies on a module sheet"));
        }
        if seg.wires.is_empty() {
            return Err(EcadError::caller("the junction's segment holds no wire"));
        }
        self.junctions.retain(|x| x.id != id);
        if let Some(s) = find_mut(&mut self.segments, seg_id) {
            s.junctions.retain(|x| *x != id);
        }
        self.join_collinear_at(seg_id, p);
        Ok(())
    }

    fn join_collinear_at(&mut self, seg: SegmentId, p: EcadPoint2D) {
        let Some(s) = self.segment(seg) else { return };
        let meeting: Vec<&Wire> = s
            .wires
            .iter()
            .filter_map(|w| self.wire(*w))
            .filter(|w| w.touches_end(p))
            .collect();
        if meeting.len() != 2 || self.ends_at(seg, p) != 2 {
            return;
        }
        let far = |w: &Wire| if w.start == p { w.end } else { w.start };
        let (a, b) = (far(meeting[0]), far(meeting[1]));
        let cross = (i64::from(p.x()) - i64::from(a.x())) * (i64::from(b.y()) - i64::from(a.y()))
            - (i64::from(p.y()) - i64::from(a.y())) * (i64::from(b.x()) - i64::from(a.x()));
        if cross != 0 {
            return;
        }
        let (keep, drop) = (meeting[0].id, meeting[1].id);
        if let Some(w) = find_mut(&mut self.wires, keep) {
            w.start = a;
            w.end = b;
        }
        self.wires.retain(|w| w.id != drop);
        if let Some(s) = find_mut(&mut self.segments, seg) {
            s.wires.retain(|w| *w != drop);
        }
    }

    // -------------------------------------------------------------- labels --

    pub(crate) fn label_layer_locked(&self) -> bool {
        self.layers
            .item_by_number(LABEL_LAYER)
            .is_some_and(|l| l.locked())
    }

    /// Every label.
    #[must_use]
    pub fn labels(&self) -> &[Label] {
        &self.labels
    }

    /// The label with id `id`.
    #[must_use]
    pub fn label(&self, id: LabelId) -> Option<&Label> {
        find(&self.labels, id)
    }

    /// The text a label shows: its net's or bus's name.
    #[must_use]
    pub fn label_value(&self, id: LabelId) -> Option<String> {
        let seg = self.segment(self.label(id)?.segment)?;
        match seg.owner {
            SegmentOwner::Net(n) => self.net(n).map(|n| n.name.clone()),
            SegmentOwner::Bus(b) => find(&self.busses, b).map(|b| b.name.clone()),
        }
    }

    /// `Labels.addByPosition(position, angle, xref)` on segment `segment` (§9.5):
    /// layer 95, size 70 mil, proportional font, ratio 8, not mirrored. Refused for a
    /// position out of range, an angle other than 0/90/180/270, or a locked layer 95.
    pub fn add_label(
        &mut self,
        segment: SegmentId,
        position: EcadPoint2D,
        angle: f64,
        xref: bool,
    ) -> Result<LabelId, EcadError> {
        if self.segment(segment).is_none() {
            return Err(no_object("segment"));
        }
        check_point(position)?;
        if !is_schematic_angle(angle) {
            return Err(EcadError::caller(format!(
                "the angle {angle} is not one of 0, 90, 180, 270"
            )));
        }
        if self.label_layer_locked() {
            return Err(EcadError::caller("layer 95 is locked"));
        }
        let label = Label {
            id: LabelId::fresh(),
            segment,
            position,
            angle,
            mirror: false,
            xref,
            alignment: TextAlignments::BottomLeftTextAlignment,
            size: SEVENTY_MIL_U,
            font: Fonts::ProportionalFont,
            ratio: 8,
            layer: LABEL_LAYER,
        };
        let id = label.id;
        self.labels.push(label);
        if let Some(s) = find_mut(&mut self.segments, segment) {
            s.labels.push(id);
        }
        Ok(id)
    }

    /// `Label.xref` (rw): resets the alignment to the default; refused while layer 95
    /// is locked.
    pub fn set_label_xref(&mut self, id: LabelId, xref: bool) -> Result<(), EcadError> {
        if self.label_layer_locked() {
            return Err(EcadError::caller("layer 95 is locked"));
        }
        let l = find_mut(&mut self.labels, id).ok_or_else(|| no_object("label"))?;
        l.xref = xref;
        l.alignment = TextAlignments::BottomLeftTextAlignment;
        Ok(())
    }

    /// The label text's mirror flag (rw).
    pub fn set_label_mirror(&mut self, id: LabelId, mirror: bool) -> Result<(), EcadError> {
        if self.label_layer_locked() {
            return Err(EcadError::caller("layer 95 is locked"));
        }
        let l = find_mut(&mut self.labels, id).ok_or_else(|| no_object("label"))?;
        l.mirror = mirror;
        Ok(())
    }

    /// The label text's angle (rw): 0, 90, 180 or 270.
    pub fn set_label_angle(&mut self, id: LabelId, angle: f64) -> Result<(), EcadError> {
        if !is_schematic_angle(angle) {
            return Err(EcadError::caller(format!(
                "the angle {angle} is not one of 0, 90, 180, 270"
            )));
        }
        if self.label_layer_locked() {
            return Err(EcadError::caller("layer 95 is locked"));
        }
        let l = find_mut(&mut self.labels, id).ok_or_else(|| no_object("label"))?;
        l.angle = angle;
        Ok(())
    }

    /// The sheet number a cross-reference label points to (§9.5): not mirrored at 0
    /// or 270, or mirrored at 180 or 270, look for the next higher-numbered sheet
    /// carrying the net, otherwise the next lower one; with nothing in that direction
    /// the other direction is searched. `None` when the net is only on this sheet
    /// (the label then shows just the net name).
    #[must_use]
    pub fn label_xref_target(&self, id: LabelId) -> Option<usize> {
        let label = self.label(id)?;
        let seg = self.segment(label.segment)?;
        let net = seg.net()?;
        let here = self.sheet_number(seg.sheet)?;
        let owner = self.sheet(seg.sheet)?.owner;
        let mut numbers: Vec<usize> = self
            .net_segments(net)
            .iter()
            .filter(|s| self.sheet(s.sheet).map(|x| x.owner) == Some(owner))
            .filter_map(|s| self.sheet_number(s.sheet))
            .filter(|n| *n != here)
            .collect();
        numbers.sort_unstable();
        numbers.dedup();
        let higher = matches!(
            (label.mirror, label.angle as i32),
            (false, 0 | 270) | (true, 180 | 270)
        );
        let up = numbers.iter().copied().find(|n| *n > here);
        let down = numbers.iter().copied().rev().find(|n| *n < here);
        if higher { up.or(down) } else { down.or(up) }
    }

    /// `Label.deleteMe` (§9.5): removes only the label; refused while layer 95 is
    /// locked or when its segment holds no wire.
    pub fn delete_label(&mut self, id: LabelId) -> Result<(), EcadError> {
        let label = self.label(id).ok_or_else(|| no_object("label"))?;
        if self.label_layer_locked() {
            return Err(EcadError::caller("layer 95 is locked"));
        }
        let seg = label.segment;
        if self.segment(seg).is_none_or(|s| s.wires.is_empty()) {
            return Err(EcadError::caller("the label's segment holds no wire"));
        }
        self.labels.retain(|l| l.id != id);
        if let Some(s) = find_mut(&mut self.segments, seg) {
            s.labels.retain(|l| *l != id);
        }
        Ok(())
    }

    // ----------------------------------------------------- no-connect marks --

    /// Every no-connect mark.
    #[must_use]
    pub fn unconnect_marks(&self) -> &[UnconnectMark] {
        &self.unconnect_marks
    }

    /// `Sheet.unconnectMarks`.
    #[must_use]
    pub fn sheet_unconnect_marks(&self, sheet: SheetId) -> Vec<&UnconnectMark> {
        self.unconnect_marks
            .iter()
            .filter(|m| self.pin_sheet(m.pin) == Some(sheet))
            .collect()
    }

    /// `UnconnectMark.position`: the marked pin's position.
    #[must_use]
    pub fn unconnect_mark_position(&self, id: UnconnectMarkId) -> Option<EcadPoint2D> {
        let m = find(&self.unconnect_marks, id)?;
        self.pin_position(m.pin)
    }

    /// `UnconnectMarks.addByPins(pins)` on sheet `sheet` (§9.6): marks one or more
    /// pins of the sheet as intentionally unconnected; all or nothing. Refused when a
    /// pin is not on the sheet, is connected, or is already marked.
    pub fn add_unconnect_marks(
        &mut self,
        sheet: SheetId,
        pins: &[PinId],
    ) -> Result<Vec<UnconnectMarkId>, EcadError> {
        if pins.is_empty() {
            return Err(EcadError::caller("at least one pin is needed"));
        }
        for (i, p) in pins.iter().enumerate() {
            if self.pin_sheet(*p) != Some(sheet) {
                return Err(EcadError::caller(format!(
                    "pins[{i}] is not a pin of this sheet"
                )));
            }
            if pins[..i].contains(p) {
                return Err(EcadError::caller(format!(
                    "pins[{i}] repeats an earlier pin"
                )));
            }
            if self.pin_is_unconnect_marked(*p) {
                return Err(EcadError::caller(format!("pins[{i}] is already marked")));
            }
            if self.pin_net(*p).is_some() {
                return Err(EcadError::caller(format!("pins[{i}] is connected")));
            }
        }
        let net = match self.no_connect_net() {
            Some(n) => n,
            None => {
                let n = Net {
                    id: NetId::fresh(),
                    name: NO_CONNECT_NET_NAME.to_owned(),
                    class: 0,
                };
                let id = n.id;
                self.nets.push(n);
                id
            }
        };
        let seg = match self
            .segments
            .iter()
            .find(|s| s.sheet == sheet && s.owner == SegmentOwner::Net(net))
        {
            Some(s) => s.id,
            None => {
                let s = Segment::new(SegmentOwner::Net(net), sheet);
                let id = s.id;
                self.segments.push(s);
                id
            }
        };
        let mut out = Vec::with_capacity(pins.len());
        for p in pins {
            if let Some(s) = find_mut(&mut self.segments, seg) {
                s.pins.push(*p);
            }
            let m = UnconnectMark {
                id: UnconnectMarkId::fresh(),
                pin: *p,
            };
            out.push(m.id);
            self.unconnect_marks.push(m);
        }
        Ok(out)
    }

    /// `UnconnectMark.deleteMe` (§9.6): the pin becomes connectable again; the sheet's
    /// part of the no-connect net goes with its last mark. Refused on a module sheet.
    pub fn delete_unconnect_mark(&mut self, id: UnconnectMarkId) -> Result<(), EcadError> {
        let m = find(&self.unconnect_marks, id).ok_or_else(|| no_object("no-connect mark"))?;
        let pin = m.pin;
        if self
            .pin_sheet(pin)
            .is_some_and(|s| self.sheet_is_module_sheet(s))
        {
            return Err(EcadError::caller("the mark lies on a module sheet"));
        }
        self.detach_pins(&[pin]);
        Ok(())
    }

    // ---------------------------------------------------------------- buses --

    /// Every bus.
    #[must_use]
    pub fn busses(&self) -> &[Bus] {
        &self.busses
    }

    /// `Sheet.busses`: the buses with a segment on `sheet`.
    #[must_use]
    pub fn sheet_busses(&self, sheet: SheetId) -> Vec<&Bus> {
        self.busses
            .iter()
            .filter(|b| {
                self.segments
                    .iter()
                    .any(|s| s.sheet == sheet && s.owner == SegmentOwner::Bus(b.id))
            })
            .collect()
    }

    /// Creates a bus drawn by `wires` on `sheet` (the bus command's entry point; the
    /// API has no bus creator). The name must be a valid bus specification.
    pub fn insert_bus(
        &mut self,
        sheet: SheetId,
        name: &str,
        wires: &[(EcadPoint2D, EcadPoint2D)],
    ) -> Result<BusId, EcadError> {
        if self.sheet(sheet).is_none() {
            return Err(no_object("sheet"));
        }
        let spec = BusSpec::parse(name)?;
        for (a, b) in wires {
            check_point(*a)?;
            check_point(*b)?;
        }
        let definition = spec.alias().and_then(|a| {
            self.bus_definitions
                .iter()
                .find(|d| d.alias.eq_ignore_ascii_case(a))
                .map(|d| d.id)
        });
        let bus = Bus {
            id: BusId::fresh(),
            name: spec.text(),
            definition,
        };
        let id = bus.id;
        self.busses.push(bus);
        let mut seg = Segment::new(SegmentOwner::Bus(id), sheet);
        for (a, b) in wires {
            let w = Wire::new(*a, *b);
            seg.wires.push(w.id);
            self.wires.push(w);
        }
        self.segments.push(seg);
        Ok(id)
    }

    /// `Bus.name` (rw): parsed as a bus specification and stored canonically; the
    /// same canonical text is a no-op; a canonical name another bus uses is refused.
    pub fn set_bus_name(&mut self, id: BusId, name: &str) -> Result<(), EcadError> {
        let text = BusSpec::parse(name)?.text();
        let current = find(&self.busses, id).ok_or_else(|| no_object("bus"))?;
        if current.name == text {
            return Ok(());
        }
        if self.busses.iter().any(|b| b.id != id && b.name == text) {
            return Err(EcadError::caller(format!(
                "the bus name {text:?} is already in use"
            )));
        }
        if let Some(bus) = find_mut(&mut self.busses, id) {
            bus.name = text;
        }
        Ok(())
    }

    /// The bus definitions of `owner` (`None` = schematic scope).
    #[must_use]
    pub fn bus_definitions(&self, owner: Option<ModuleId>) -> Vec<&BusDefinition> {
        self.bus_definitions
            .iter()
            .filter(|d| d.owner == owner)
            .collect()
    }

    /// The bus definition with id `id`.
    #[must_use]
    pub fn bus_definition(&self, id: BusDefinitionId) -> Option<&BusDefinition> {
        find(&self.bus_definitions, id)
    }

    fn alias_taken(
        &self,
        owner: Option<ModuleId>,
        alias: &str,
        skip: Option<BusDefinitionId>,
    ) -> bool {
        !alias.is_empty()
            && self.bus_definitions.iter().any(|d| {
                d.owner == owner && Some(d.id) != skip && d.alias.eq_ignore_ascii_case(alias)
            })
    }

    /// Creates a bus definition in `owner`'s scope from a full specification (the bus
    /// command's entry point; the API collection has no creator). An alias another
    /// definition of the scope already uses refuses.
    pub fn insert_bus_definition(
        &mut self,
        owner: Option<ModuleId>,
        spec: &str,
    ) -> Result<BusDefinitionId, EcadError> {
        if let Some(m) = owner
            && self.module(m).is_none()
        {
            return Err(no_object("module"));
        }
        let parsed = BusSpec::parse(spec)?;
        let alias = parsed.alias().unwrap_or("").to_owned();
        if self.alias_taken(owner, &alias, None) {
            return Err(EcadError::caller(format!(
                "the bus alias {alias:?} is already in use"
            )));
        }
        let d = BusDefinition {
            id: BusDefinitionId::fresh(),
            owner,
            alias,
            members: parsed.member_text(),
        };
        let id = d.id;
        self.bus_definitions.push(d);
        Ok(id)
    }

    /// `BusDefinition.alias` (rw): refused on an anonymous definition and for an
    /// empty alias; no character rules apply; refused when another definition of the
    /// scope uses the alias (case-insensitive).
    pub fn set_bus_definition_alias(
        &mut self,
        id: BusDefinitionId,
        alias: &str,
    ) -> Result<(), EcadError> {
        let def = self
            .bus_definition(id)
            .ok_or_else(|| no_object("bus definition"))?;
        if def.alias.is_empty() {
            return Err(EcadError::caller(
                "an anonymous bus definition cannot be given an alias",
            ));
        }
        if alias.is_empty() {
            return Err(EcadError::caller("the bus alias must not be empty"));
        }
        let alias = alias.to_uppercase();
        if self.alias_taken(def.owner, &alias, Some(id)) {
            return Err(EcadError::caller(format!(
                "the bus alias {alias:?} is already in use"
            )));
        }
        if let Some(d) = find_mut(&mut self.bus_definitions, id) {
            d.alias = alias;
        }
        Ok(())
    }

    /// `BusDefinition.spec` (rw): refused when empty; the same text is a no-op;
    /// otherwise the text is stored as given, without checking the grammar. The
    /// alias is taken from it: the upper-cased alias when the text parses with one,
    /// else the definition becomes anonymous.
    pub fn set_bus_definition_spec(
        &mut self,
        id: BusDefinitionId,
        spec: &str,
    ) -> Result<(), EcadError> {
        let def = self
            .bus_definition(id)
            .ok_or_else(|| no_object("bus definition"))?;
        if spec.is_empty() {
            return Err(EcadError::caller("the bus specification must not be empty"));
        }
        if def.spec() == spec {
            return Ok(());
        }
        let (alias, members) = match BusSpec::parse(spec)
            .ok()
            .and_then(|p| p.alias().map(str::to_owned))
        {
            Some(alias) => {
                let rest = spec.split_once(':').map_or(spec, |(_, r)| r);
                (alias, rest.to_owned())
            }
            None => (String::new(), spec.to_owned()),
        };
        if let Some(d) = find_mut(&mut self.bus_definitions, id) {
            d.alias = alias;
            d.members = members;
        }
        Ok(())
    }
}

/// Validates a net name given by the caller: not empty, no whitespace, no `;`.
fn validate_net_name(name: &str) -> Result<(), EcadError> {
    if name.is_empty() {
        return Err(EcadError::caller("the net name must not be empty"));
    }
    if name.chars().any(|c| c.is_whitespace() || c == ';') {
        return Err(EcadError::caller(format!(
            "the net name {name:?} must not contain whitespace or ';'"
        )));
    }
    Ok(())
}

/// The path with bend-style corners inserted on legs that change both X and Y.
pub(crate) fn expand_path(points: &[EcadPoint2D], bend: BendStyles) -> Vec<EcadPoint2D> {
    let mut out = vec![points[0]];
    for w in points.windows(2) {
        let (a, b) = ((w[0].x(), w[0].y()), (w[1].x(), w[1].y()));
        for q in bend.wire_points(a, b).into_iter().skip(1) {
            let p = EcadPoint2D::create(q.0, q.1);
            if out.last() != Some(&p) {
                out.push(p);
            }
        }
    }
    out
}

/// The grid step of `Nets.addByPins`: 0.1 inch.
pub const PIN_ROUTE_GRID: i32 = INCH_01_U;

/// How far (in grid steps) the router may leave the box around the terminals.
const PIN_ROUTE_MARGIN: i64 = 20;
/// Most pins routed in one `addByPins` batch.
const PIN_ROUTE_BATCH: usize = 20;

/// The order `addByPins` routes its pins in, as indices into `positions`.
///
/// Pins are bucketed by exact y (rows) and by exact x (columns). The direction whose
/// buckets of two or more pins hold more pins wins, rows on a tie; each such bucket is
/// one unit sorted along it, every other pin a unit of its own in input order. Units
/// are ordered by their nearest pin's Manhattan distance from the leftmost (then
/// highest) pin, ties by their first pin's input position.
fn pin_route_order(positions: &[EcadPoint2D]) -> Vec<usize> {
    let n = positions.len();
    let Some(anchor) = (0..n).min_by_key(|i| (positions[*i].x(), -i64::from(positions[*i].y())))
    else {
        return Vec::new();
    };
    let buckets = |key: &dyn Fn(EcadPoint2D) -> i32| -> Vec<Vec<usize>> {
        let mut out: Vec<(i32, Vec<usize>)> = Vec::new();
        for (i, p) in positions.iter().enumerate() {
            match out.iter_mut().find(|(k, _)| *k == key(*p)) {
                Some(b) => b.1.push(i),
                None => out.push((key(*p), vec![i])),
            }
        }
        out.into_iter()
            .map(|(_, b)| b)
            .filter(|b| b.len() >= 2)
            .collect()
    };
    let rows = buckets(&|p| p.y());
    let cols = buckets(&|p| p.x());
    let score = |b: &[Vec<usize>]| b.iter().map(Vec::len).sum::<usize>();
    let (mut units, along_x) = if score(&rows) >= score(&cols) {
        (rows, true)
    } else {
        (cols, false)
    };
    for u in &mut units {
        u.sort_by_key(|i| {
            if along_x {
                positions[*i].x()
            } else {
                positions[*i].y()
            }
        });
    }
    for i in 0..n {
        if !units.iter().any(|u| u.contains(&i)) {
            units.push(vec![i]);
        }
    }
    let a = positions[anchor];
    let dist = |i: usize| {
        (i64::from(positions[i].x()) - i64::from(a.x())).abs()
            + (i64::from(positions[i].y()) - i64::from(a.y())).abs()
    };
    units.sort_by_key(|u| (u.iter().map(|i| dist(*i)).min().unwrap_or(0), u[0]));
    units.into_iter().flatten().collect()
}

type Cell = (i64, i64);

/// Splits every leg at the end points of other legs that lie strictly inside it, so
/// T-joins between routed legs become wire ends.
fn split_legs(legs: &[(EcadPoint2D, EcadPoint2D)]) -> Vec<(EcadPoint2D, EcadPoint2D)> {
    let ends: Vec<EcadPoint2D> = legs.iter().flat_map(|(a, b)| [*a, *b]).collect();
    let mut out = Vec::new();
    for (a, b) in legs {
        let probe = Wire::new(*a, *b);
        let mut cuts: Vec<EcadPoint2D> = ends
            .iter()
            .copied()
            .filter(|p| probe.interior(*p))
            .collect();
        cuts.sort_by_key(|p| {
            (i64::from(p.x()) - i64::from(a.x())).abs()
                + (i64::from(p.y()) - i64::from(a.y())).abs()
        });
        cuts.dedup();
        let mut from = *a;
        for c in cuts {
            out.push((from, c));
            from = c;
        }
        out.push((from, *b));
    }
    out
}

impl Schematic {
    /// `Nets.addByPins(pins, netName, netClass, mergePolicy)` on sheet `sheet`
    /// (§9.1): connects two or more distinct pins of the sheet by a path routed on a
    /// 0.1 inch grid anchored at the leftmost pin. Each pin leaves its symbol by a stub
    /// to the grid point one step outside its tip. The pins are ordered by
    /// the row/column rule of `pin_route_order` and routed in batches of up to 20 (each later batch repeats
    /// the previous batch's last pin): the first batch starts from its closest pair,
    /// then the nearest unconnected pin (or group of pins already sharing a net) joins
    /// the tree, ties by that order, each connection found by an A* search that
    /// avoids other nets' wires and foreign pins. A pin already on a
    /// net may be reached anywhere on that net's wires. When all pins already share
    /// one net nothing changes. Fails when no path is found, or for a pin marked not
    /// connected or of direction NC; naming and merging follow `addByPath`.
    pub fn add_by_pins(
        &mut self,
        sheet: SheetId,
        pins: &[PinId],
        net_name: &str,
        net_class: Option<usize>,
        policy: NetMergePolicies,
    ) -> Result<NetRouteResult, EcadError> {
        if self.sheet(sheet).is_none() {
            return Err(EcadError::caller(
                "the collection is not of a sheet of this schematic",
            ));
        }
        if pins.len() < 2 {
            return Err(EcadError::caller("at least two pins are needed"));
        }
        for (i, p) in pins.iter().enumerate() {
            let pin = self
                .pin(*p)
                .ok_or_else(|| EcadError::caller(format!("pins[{i}] does not exist")))?;
            if self.pin_sheet(*p) != Some(sheet) {
                return Err(EcadError::caller(format!("pins[{i}] is not on this sheet")));
            }
            if pins[..i].contains(p) {
                return Err(EcadError::caller(format!(
                    "pins[{i}] repeats an earlier pin"
                )));
            }
            if self.pin_is_unconnect_marked(*p) {
                return Err(EcadError::caller(format!(
                    "pins[{i}] is marked as not connected"
                )));
            }
            if pin.spec.direction == PinDirections::NCPinDirection {
                return Err(EcadError::caller(format!(
                    "pins[{i}] is a no-connection pin"
                )));
            }
        }
        let first = self.pin_net(pins[0]);
        if let Some(net) = first
            && pins.iter().all(|p| self.pin_net(*p) == Some(net))
        {
            return Ok(NetRouteResult {
                net,
                created_net: false,
                wires: Vec::new(),
                junctions: Vec::new(),
                split_wires: Vec::new(),
                merged_net_names: Vec::new(),
            });
        }

        // The grid, anchored at the leftmost (then lowest) pin.
        let positions: Vec<EcadPoint2D> = pins
            .iter()
            .map(|p| self.pin_position(*p).unwrap_or_default())
            .collect();
        let anchor = (0..pins.len())
            .min_by_key(|i| (positions[*i].x(), positions[*i].y()))
            .unwrap_or(0);
        let origin = positions[anchor];
        let g = i64::from(PIN_ROUTE_GRID);
        let to_cell = |p: EcadPoint2D| -> Cell {
            let dx = i64::from(p.x()) - i64::from(origin.x());
            let dy = i64::from(p.y()) - i64::from(origin.y());
            (
                (dx as f64 / g as f64).round() as i64,
                (dy as f64 / g as f64).round() as i64,
            )
        };
        let to_point = |c: Cell| -> EcadPoint2D {
            let x = i64::from(origin.x()) + c.0 * g;
            let y = i64::from(origin.y()) + c.1 * g;
            EcadPoint2D::create(
                i32::try_from(x).unwrap_or(i32::MAX),
                i32::try_from(y).unwrap_or(i32::MAX),
            )
        };
        let on_grid = |p: EcadPoint2D| to_point(to_cell(p)) == p;

        // Terminals one step outside each pin tip.
        let mut terminals: Vec<Cell> = Vec::with_capacity(pins.len());
        for (i, p) in pins.iter().enumerate() {
            let dir = self.pin_outward(*p).unwrap_or(0);
            let (sx, sy) = match dir {
                90 => (0, 1),
                180 => (-1, 0),
                270 => (0, -1),
                _ => (1, 0),
            };
            let near = to_cell(positions[i]);
            terminals.push((near.0 + sx, near.1 + sy));
        }

        // Groups: pins sharing a net form one group, which may be reached anywhere on
        // that net's wires on this sheet.
        let mut groups: Vec<(Option<NetId>, Vec<usize>)> = Vec::new();
        for (i, p) in pins.iter().enumerate() {
            let net = self.pin_net(*p);
            match groups.iter_mut().find(|(n, _)| net.is_some() && *n == net) {
                Some(gr) => gr.1.push(i),
                None => groups.push((net, vec![i])),
            }
        }
        let involved: Vec<NetId> = groups.iter().filter_map(|(n, _)| *n).collect();
        let net_cells = |net: NetId| -> Vec<Cell> {
            let mut cells = Vec::new();
            for seg in self
                .segments
                .iter()
                .filter(|s| s.sheet == sheet && s.owner == SegmentOwner::Net(net))
            {
                for w in seg.wires.iter().filter_map(|w| self.wire(*w)) {
                    let (a, b) = (to_cell(w.start), to_cell(w.end));
                    if !on_grid(w.start) || !on_grid(w.end) || (a.0 != b.0 && a.1 != b.1) {
                        continue;
                    }
                    let steps = (b.0 - a.0).abs().max((b.1 - a.1).abs());
                    for k in 0..=steps {
                        cells.push((
                            a.0 + (b.0 - a.0).signum() * k,
                            a.1 + (b.1 - a.1).signum() * k,
                        ));
                    }
                }
            }
            cells
        };
        let targets: Vec<Vec<Cell>> = groups
            .iter()
            .map(|(net, members)| {
                let mut t: Vec<Cell> = members.iter().map(|i| terminals[*i]).collect();
                if let Some(n) = net {
                    t.extend(net_cells(*n));
                }
                t
            })
            .collect();

        // Obstacles: other nets' wires and pins outside the routed set.
        let mut blocked: std::collections::HashSet<Cell> = std::collections::HashSet::new();
        for seg in self.segments.iter().filter(|s| s.sheet == sheet) {
            if let SegmentOwner::Net(n) = seg.owner
                && involved.contains(&n)
            {
                continue;
            }
            for w in seg.wires.iter().filter_map(|w| self.wire(*w)) {
                let (a, b) = (to_cell(w.start), to_cell(w.end));
                let steps = (b.0 - a.0).abs().max((b.1 - a.1).abs()).max(1);
                for k in 0..=steps {
                    let x = a.0 as f64 + (b.0 - a.0) as f64 * k as f64 / steps as f64;
                    let y = a.1 as f64 + (b.1 - a.1) as f64 * k as f64 / steps as f64;
                    blocked.insert((x.round() as i64, y.round() as i64));
                }
            }
        }
        for pin in &self.pins {
            if self.pin_sheet(pin.id) == Some(sheet)
                && let Some(p) = self.pin_position(pin.id)
                && on_grid(p)
            {
                blocked.insert(to_cell(p));
            }
        }
        for t in targets.iter().flatten() {
            blocked.remove(t);
        }

        // The search box.
        let all: Vec<Cell> = targets.iter().flatten().copied().collect();
        let lo = (
            all.iter().map(|c| c.0).min().unwrap_or(0) - PIN_ROUTE_MARGIN,
            all.iter().map(|c| c.1).min().unwrap_or(0) - PIN_ROUTE_MARGIN,
        );
        let hi = (
            all.iter().map(|c| c.0).max().unwrap_or(0) + PIN_ROUTE_MARGIN,
            all.iter().map(|c| c.1).max().unwrap_or(0) + PIN_ROUTE_MARGIN,
        );

        // Routing order: pins sharing exact rows (or columns, when more pins share
        // columns) form units, ordered by Manhattan distance from the leftmost (then
        // highest) pin; the sequence is routed in batches of up to 20 pins, each later
        // batch repeating the previous batch's last pin.
        let order = pin_route_order(&positions);
        let rank_of_group = |gi: usize| -> usize {
            groups[gi]
                .1
                .iter()
                .filter_map(|i| order.iter().position(|o| o == i))
                .min()
                .unwrap_or(usize::MAX)
        };
        let group_of =
            |i: usize| -> usize { groups.iter().position(|(_, m)| m.contains(&i)).unwrap_or(0) };
        let manhattan = |a: &[Cell], b: &[Cell]| -> i64 {
            a.iter()
                .flat_map(|x| b.iter().map(move |y| (x.0 - y.0).abs() + (x.1 - y.1).abs()))
                .min()
                .unwrap_or(i64::MAX)
        };
        let mut tree: Vec<Cell> = Vec::new();
        let mut connected: Vec<usize> = Vec::new();
        let mut paths: Vec<Vec<Cell>> = Vec::new();
        let mut from = 0;
        while from < order.len() {
            let start = if from == 0 { 0 } else { from - 1 };
            let end = (start + PIN_ROUTE_BATCH).min(order.len());
            let mut pending: Vec<usize> = Vec::new();
            for i in &order[start..end] {
                let g = group_of(*i);
                if !connected.contains(&g) && !pending.contains(&g) {
                    pending.push(g);
                }
            }
            pending.sort_by_key(|g| rank_of_group(*g));
            if tree.is_empty() {
                // The first batch starts from its closest pair of groups.
                let mut first = pending[0];
                let mut best = (i64::MAX, usize::MAX, usize::MAX);
                for (x, a) in pending.iter().enumerate() {
                    for b in &pending[x + 1..] {
                        let key = (
                            manhattan(&targets[*a], &targets[*b]),
                            rank_of_group(*a),
                            rank_of_group(*b),
                        );
                        if key < best {
                            best = key;
                            first = *a;
                        }
                    }
                }
                tree = targets[first].clone();
                connected.push(first);
                pending.retain(|g| *g != first);
            }
            while !pending.is_empty() {
                let (k, gi) = pending
                    .iter()
                    .copied()
                    .enumerate()
                    .min_by_key(|(_, gi)| (manhattan(&targets[*gi], &tree), rank_of_group(*gi)))
                    .unwrap_or((0, pending[0]));
                pending.remove(k);
                let path = astar(&tree, &targets[gi], &blocked, lo, hi)
                    .ok_or_else(|| EcadError::caller("no path connects the pins"))?;
                tree.extend(path.iter().copied());
                tree.extend(targets[gi].iter().copied());
                connected.push(gi);
                paths.push(path);
            }
            from = end;
        }

        // Legs: a stub for every pin not yet connected, and for a connected pin whose
        // terminal a path uses off its net; then each routed path with collinear steps
        // merged.
        let used: Vec<Cell> = paths.iter().flat_map(|p| [p[0], p[p.len() - 1]]).collect();
        let mut legs: Vec<(EcadPoint2D, EcadPoint2D)> = Vec::new();
        for (i, t) in terminals.iter().enumerate() {
            let needed = match self.pin_net(pins[i]) {
                None => true,
                Some(n) => used.contains(t) && !net_cells(n).contains(t),
            };
            if !needed {
                continue;
            }
            let pts = expand_path(
                &[positions[i], to_point(*t)],
                BendStyles::HorizontalThenVerticalBendStyle,
            );
            legs.extend(pts.windows(2).map(|w| (w[0], w[1])));
        }
        for path in &paths {
            let mut corners: Vec<Cell> = vec![path[0]];
            for w in path.windows(3) {
                if (w[1].0 - w[0].0, w[1].1 - w[0].1) != (w[2].0 - w[1].0, w[2].1 - w[1].1) {
                    corners.push(w[1]);
                }
            }
            if path.len() > 1 {
                corners.push(path[path.len() - 1]);
            }
            legs.extend(corners.windows(2).map(|w| (to_point(w[0]), to_point(w[1]))));
        }
        legs.retain(|(a, b)| a != b);
        let mut unique: Vec<(EcadPoint2D, EcadPoint2D)> = Vec::new();
        for l in legs {
            if !unique.iter().any(|u| *u == l || (u.0 == l.1 && u.1 == l.0)) {
                unique.push(l);
            }
        }
        let legs = split_legs(&unique);
        self.route_legs(sheet, &legs, net_name, net_class, policy)
    }
}

/// A* on the grid from any cell of `from` to any cell of `to`, 4-connected, staying
/// inside `lo..=hi` and off `blocked`. Ties break on the lower cost so far, then the
/// lower cell coordinates.
fn astar(
    from: &[Cell],
    to: &[Cell],
    blocked: &std::collections::HashSet<Cell>,
    lo: Cell,
    hi: Cell,
) -> Option<Vec<Cell>> {
    use std::cmp::Reverse;
    use std::collections::{BinaryHeap, HashMap};
    let goal: std::collections::HashSet<Cell> = to.iter().copied().collect();
    let h = |c: Cell| {
        to.iter()
            .map(|t| (t.0 - c.0).abs() + (t.1 - c.1).abs())
            .min()
            .unwrap_or(0)
    };
    let mut open = BinaryHeap::new();
    let mut best: HashMap<Cell, i64> = HashMap::new();
    let mut came: HashMap<Cell, Cell> = HashMap::new();
    for c in from {
        best.insert(*c, 0);
        open.push(Reverse((h(*c), 0i64, *c)));
    }
    while let Some(Reverse((_, g, c))) = open.pop() {
        if best.get(&c).is_some_and(|b| *b < g) {
            continue;
        }
        if goal.contains(&c) {
            let mut path = vec![c];
            let mut cur = c;
            while let Some(prev) = came.get(&cur) {
                path.push(*prev);
                cur = *prev;
            }
            path.reverse();
            return Some(path);
        }
        for (dx, dy) in [(1, 0), (0, 1), (-1, 0), (0, -1)] {
            let n = (c.0 + dx, c.1 + dy);
            if n.0 < lo.0 || n.1 < lo.1 || n.0 > hi.0 || n.1 > hi.1 || blocked.contains(&n) {
                continue;
            }
            let ng = g + 1;
            if best.get(&n).is_none_or(|b| ng < *b) {
                best.insert(n, ng);
                came.insert(n, c);
                open.push(Reverse((ng + h(n), ng, n)));
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schematic::fixtures::place;

    const IN: i32 = 812_800; // 0.1 inch

    fn p(x: i32, y: i32) -> EcadPoint2D {
        EcadPoint2D::create(x, y)
    }

    fn sch1() -> (Schematic, SheetId) {
        let sch = Schematic::new("t.sch");
        let s = sch.sheets()[0].id();
        (sch, s)
    }

    fn path(
        sch: &mut Schematic,
        s: SheetId,
        pts: &[EcadPoint2D],
        name: &str,
        policy: NetMergePolicies,
    ) -> Result<NetRouteResult, EcadError> {
        sch.add_by_path(
            s,
            pts,
            name,
            None,
            policy,
            BendStyles::HorizontalThenVerticalBendStyle,
        )
    }

    const FAIL: NetMergePolicies = NetMergePolicies::FailOnConflictNetMergePolicy;
    const MERGE: NetMergePolicies = NetMergePolicies::MergeNetMergePolicy;

    #[test]
    fn path_creates_net_with_generated_name_and_bends() {
        let (mut sch, s) = sch1();
        let r = path(&mut sch, s, &[p(0, 0), p(10 * IN, 5 * IN)], "", FAIL).unwrap();
        assert!(r.created_net);
        assert_eq!(sch.net(r.net).unwrap().name(), "N$1");
        // Horizontal then vertical: corner at (end.x, start.y).
        assert_eq!(r.wires.len(), 2);
        assert_eq!(sch.wire(r.wires[0]).unwrap().end(), p(10 * IN, 0));
        let r2 = path(&mut sch, s, &[p(0, 20 * IN), p(5 * IN, 20 * IN)], "", FAIL).unwrap();
        assert_eq!(sch.net(r2.net).unwrap().name(), "N$2");
    }

    #[test]
    fn path_validation_is_all_or_nothing() {
        let (mut sch, s) = sch1();
        assert!(path(&mut sch, s, &[p(0, 0)], "", FAIL).is_err());
        let e = path(&mut sch, s, &[p(0, 0), p(1, 0), p(1, 0)], "", FAIL).unwrap_err();
        assert!(e.text().contains("points[2]"));
        assert!(path(&mut sch, s, &[p(0, 0), p(640_000_001, 0)], "", FAIL).is_err());
        assert!(
            path(&mut sch, s, &[p(0, 0), p(1, 0)], "N$7", FAIL).is_err(),
            "reserved"
        );
        assert!(path(&mut sch, s, &[p(0, 0), p(1, 0)], "A B", FAIL).is_err());
        assert!(sch.nets().is_empty() && sch.wires.is_empty());
    }

    #[test]
    fn pins_connect_and_marked_or_nc_pins_refuse() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 10 * IN, 0);
        let p1 = sch.instance_pin_by_name(r1, "2").unwrap().id();
        let p2 = sch.instance_pin_by_name(r2, "1").unwrap().id();
        let a = sch.pin_position(p1).unwrap();
        let b = sch.pin_position(p2).unwrap();
        let res = path(&mut sch, s, &[a, b], "SIG", FAIL).unwrap();
        assert_eq!(sch.pin_net(p1), Some(res.net));
        assert_eq!(sch.pin_net(p2), Some(res.net));
        assert_eq!(sch.net_pins(res.net).len(), 2);

        let free = sch.instance_pin_by_name(r1, "1").unwrap().id();
        sch.add_unconnect_marks(s, &[free]).unwrap();
        let fp = sch.pin_position(free).unwrap();
        assert!(path(&mut sch, s, &[fp, p(fp.x(), 9 * IN)], "", FAIL).is_err());
        let nc = place(&mut sch, s, "NC", 50 * IN, 50 * IN);
        let ncp = sch.instance_pins(nc)[0].id();
        let q = sch.pin_position(ncp).unwrap();
        assert!(path(&mut sch, s, &[q, p(q.x() + IN, q.y())], "", FAIL).is_err());
    }

    #[test]
    fn mid_wire_point_splits_and_dots_a_tee() {
        let (mut sch, s) = sch1();
        let first = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        let tee = path(&mut sch, s, &[p(5 * IN, 0), p(5 * IN, 5 * IN)], "", FAIL).unwrap();
        assert_eq!(tee.net, first.net);
        assert_eq!(tee.split_wires, first.wires);
        assert_eq!(tee.junctions.len(), 1);
        assert_eq!(
            sch.junction(tee.junctions[0]).unwrap().position(),
            p(5 * IN, 0)
        );
        assert_eq!(sch.junction(tee.junctions[0]).unwrap().diameter(), 325_120);
        let segs = sch.net_segments(first.net);
        assert_eq!(segs.len(), 1);
        assert_eq!(segs[0].wires().len(), 3);
        assert_eq!(
            sch.segment_total_length(segs[0].id()),
            Some(15.0 * f64::from(IN))
        );
    }

    #[test]
    fn end_to_end_join_has_no_dot_and_crossing_does_not_connect() {
        let (mut sch, s) = sch1();
        let a = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        let b = path(&mut sch, s, &[p(10 * IN, 0), p(20 * IN, 0)], "", FAIL).unwrap();
        assert_eq!(a.net, b.net);
        assert!(b.junctions.is_empty());
        let c = path(
            &mut sch,
            s,
            &[p(5 * IN, -5 * IN), p(5 * IN, 5 * IN)],
            "",
            FAIL,
        )
        .unwrap();
        assert_ne!(c.net, a.net, "a crossing leg does not connect");
        // A third wire end at the shared end point makes a dot.
        let d = path(&mut sch, s, &[p(10 * IN, 0), p(10 * IN, 9 * IN)], "", FAIL).unwrap();
        assert_eq!(d.junctions.len(), 1);
    }

    #[test]
    fn joining_two_pieces_merges_segments_and_generated_names_never_conflict() {
        let (mut sch, s) = sch1();
        let a = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        let b = path(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "VCC",
            FAIL,
        )
        .unwrap();
        let j = path(&mut sch, s, &[p(0, 0), p(0, 10 * IN)], "", FAIL).unwrap();
        assert_eq!(j.net, b.net, "the user name beats the generated one");
        assert_eq!(j.merged_net_names, ["N$1"]);
        assert!(sch.net(a.net).is_none());
        assert_eq!(sch.net_segments(b.net).len(), 1);
    }

    #[test]
    fn conflicting_names_follow_the_policy() {
        let (mut sch, s) = sch1();
        path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "A", FAIL).unwrap();
        path(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "B",
            FAIL,
        )
        .unwrap();
        let bridge = [p(0, 0), p(0, 10 * IN)];
        assert!(path(&mut sch, s, &bridge, "", FAIL).is_err());
        assert!(
            path(&mut sch, s, &bridge, "", MERGE).is_err(),
            "same level needs a name"
        );
        assert_eq!(sch.nets().len(), 2);
        let r = path(&mut sch, s, &bridge, "C", MERGE).unwrap();
        assert_eq!(sch.net(r.net).unwrap().name(), "C");
        assert_eq!(sch.nets().len(), 1);
        // A given name differing from a connected user name conflicts under Fail.
        assert!(path(&mut sch, s, &[p(10 * IN, 0), p(20 * IN, 0)], "D", FAIL).is_err());
        // The same name is no conflict.
        assert!(path(&mut sch, s, &[p(10 * IN, 0), p(20 * IN, 0)], "C", FAIL).is_ok());
    }

    #[test]
    fn same_name_on_another_sheet_is_the_same_net() {
        let (mut sch, s1) = sch1();
        let s2 = sch.add_sheet("", "").unwrap();
        let a = path(&mut sch, s1, &[p(0, 0), p(IN, 0)], "CLK", FAIL).unwrap();
        let b = path(&mut sch, s2, &[p(0, 0), p(IN, 0)], "CLK", FAIL).unwrap();
        assert_eq!(a.net, b.net);
        assert!(!b.created_net);
        assert_eq!(sch.net_segments(a.net).len(), 2);
    }

    #[test]
    fn bus_member_names_never_join_other_names() {
        let (mut sch, s) = sch1();
        sch.insert_bus(s, "D[0..3]", &[(p(0, 50 * IN), p(10 * IN, 50 * IN))])
            .unwrap();
        path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "D1", FAIL).unwrap();
        path(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "X",
            FAIL,
        )
        .unwrap();
        assert!(path(&mut sch, s, &[p(0, 0), p(0, 10 * IN)], "Y", MERGE).is_err());
    }

    #[test]
    fn class_conflicts_under_fail_policy() {
        let (mut sch, s) = sch1();
        let c = sch.classes_mut().add("power", 0, 0, 0).unwrap();
        let a = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        sch.set_net_class(a.net, c).unwrap();
        path(&mut sch, s, &[p(0, 10 * IN), p(10 * IN, 10 * IN)], "", FAIL).unwrap();
        assert!(path(&mut sch, s, &[p(0, 0), p(0, 10 * IN)], "", FAIL).is_err());
        let m = path(&mut sch, s, &[p(0, 0), p(0, 10 * IN)], "", MERGE).unwrap();
        assert_eq!(sch.net(m.net).unwrap().net_class(), c);
        assert!(sch.set_net_class(m.net, 9).is_err());
    }

    #[test]
    fn junction_add_rules() {
        let (mut sch, s) = sch1();
        let a = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        assert!(sch.add_junction(s, p(3, 3)).is_err(), "no wire there");
        let j = sch.add_junction(s, p(4 * IN, 0)).unwrap();
        assert_eq!(sch.junction_net(j), Some(a.net));
        assert_eq!(sch.net_segments(a.net)[0].wires().len(), 2, "split there");
        assert!(sch.add_junction(s, p(4 * IN, 0)).is_err(), "already a dot");
        // A lone wire end takes a dot without a split.
        sch.add_junction(s, p(10 * IN, 0)).unwrap();
        assert_eq!(sch.net_segments(a.net)[0].wires().len(), 2);
        // Two nets meeting refuse.
        path(&mut sch, s, &[p(20 * IN, 0), p(30 * IN, 0)], "", FAIL).unwrap();
        path(
            &mut sch,
            s,
            &[p(25 * IN, -5 * IN), p(25 * IN, 5 * IN)],
            "",
            FAIL,
        )
        .unwrap();
        assert!(sch.add_junction(s, p(25 * IN, 0)).is_err());
    }

    #[test]
    fn junction_joins_separate_segments_of_one_net() {
        let (mut sch, s1) = sch1();
        let a = path(&mut sch, s1, &[p(0, 0), p(10 * IN, 0)], "N", FAIL).unwrap();
        // Same name, separate piece crossing the first one at x = 5.
        path(
            &mut sch,
            s1,
            &[p(5 * IN, -5 * IN), p(5 * IN, 5 * IN)],
            "N",
            FAIL,
        )
        .unwrap();
        assert_eq!(sch.net_segments(a.net).len(), 2);
        sch.add_junction(s1, p(5 * IN, 0)).unwrap();
        assert_eq!(sch.net_segments(a.net).len(), 1);
    }

    #[test]
    fn add_junctions_is_all_or_nothing() {
        let (mut sch, s) = sch1();
        path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        let before = sch.clone();
        let e = sch
            .add_junctions(s, &[p(2 * IN, 0), p(3 * IN, 7)])
            .unwrap_err();
        assert!(e.text().contains("positions[1]"));
        assert_eq!(sch, before);
        assert!(
            sch.add_junctions(s, &[p(2 * IN, 0), p(4 * IN, 0), p(2 * IN, 0)])
                .is_err()
        );
        assert_eq!(
            sch.add_junctions(s, &[p(2 * IN, 0), p(4 * IN, 0)])
                .unwrap()
                .len(),
            2
        );
    }

    #[test]
    fn deleting_a_split_junction_rejoins_the_wire() {
        let (mut sch, s) = sch1();
        let a = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        let j = sch.add_junction(s, p(4 * IN, 0)).unwrap();
        sch.delete_junction(j).unwrap();
        let seg = sch.net_segments(a.net)[0];
        assert_eq!(seg.wires().len(), 1);
        let w = sch.wire(seg.wires()[0]).unwrap();
        assert_eq!((w.start(), w.end()), (p(0, 0), p(10 * IN, 0)));
    }

    #[test]
    fn labels() {
        let (mut sch, s1) = sch1();
        let s2 = sch.add_sheet("", "").unwrap();
        let s3 = sch.add_sheet("", "").unwrap();
        let a = path(&mut sch, s2, &[p(0, 0), p(IN, 0)], "CLK", FAIL).unwrap();
        path(&mut sch, s1, &[p(0, 0), p(IN, 0)], "CLK", FAIL).unwrap();
        let seg = sch
            .net_segments(a.net)
            .into_iter()
            .find(|x| x.sheet() == s2)
            .unwrap()
            .id();
        let l = sch.add_label(seg, p(0, 0), 0.0, true).unwrap();
        let label = sch.label(l).unwrap();
        assert_eq!(
            (label.size(), label.ratio(), label.layer()),
            (568_960, 8, 95)
        );
        assert_eq!(label.font(), Fonts::ProportionalFont);
        assert_eq!(sch.label_value(l).as_deref(), Some("CLK"));
        // Angle 0, not mirrored: next higher sheet; none carries CLK, so fall back down.
        assert_eq!(sch.label_xref_target(l), Some(1));
        path(&mut sch, s3, &[p(0, 0), p(IN, 0)], "CLK", FAIL).unwrap();
        assert_eq!(sch.label_xref_target(l), Some(3));
        sch.set_label_angle(l, 90.0).unwrap();
        assert_eq!(sch.label_xref_target(l), Some(1));
        sch.set_label_mirror(l, true).unwrap();
        assert_eq!(sch.label_xref_target(l), Some(1), "mirrored 90 looks down");
        sch.set_label_angle(l, 270.0).unwrap();
        assert_eq!(sch.label_xref_target(l), Some(3));
        assert!(sch.add_label(seg, p(0, 0), 45.0, false).is_err());
        sch.set_net_name(a.net, "CLK2").unwrap();
        assert_eq!(sch.label_value(l).as_deref(), Some("CLK2"));
        sch.layers_mut()
            .item_by_number_mut(95)
            .unwrap()
            .set_locked(true);
        assert!(sch.delete_label(l).is_err());
        assert!(sch.add_label(seg, p(0, 0), 0.0, false).is_err());
        sch.layers_mut()
            .item_by_number_mut(95)
            .unwrap()
            .set_locked(false);
        sch.delete_label(l).unwrap();
    }

    #[test]
    fn no_connect_marks() {
        let (mut sch, s) = sch1();
        let r = place(&mut sch, s, "R", 0, 0);
        let p1 = sch.instance_pin_by_name(r, "1").unwrap().id();
        let p2 = sch.instance_pin_by_name(r, "2").unwrap().id();
        assert!(sch.add_unconnect_marks(s, &[p1, p1]).is_err());
        let marks = sch.add_unconnect_marks(s, &[p1, p2]).unwrap();
        assert!(sch.pin_is_unconnect_marked(p1));
        let nc = sch.net_by_name(NO_CONNECT_NET_NAME).unwrap().id();
        assert_eq!(sch.pin_net(p1), Some(nc));
        assert!(sch.add_unconnect_marks(s, &[p1]).is_err(), "already marked");
        assert!(sch.delete_net(nc).is_err(), "the net holds marks");
        assert_eq!(sch.unconnect_mark_position(marks[1]), sch.pin_position(p2));
        sch.delete_unconnect_mark(marks[0]).unwrap();
        assert!(sch.net_by_name(NO_CONNECT_NET_NAME).is_some());
        sch.delete_unconnect_mark(marks[1]).unwrap();
        assert!(sch.net_by_name(NO_CONNECT_NET_NAME).is_none());
        assert_eq!(sch.pin_net(p1), None);
        // A connected pin cannot be marked.
        let q = sch.pin_position(p1).unwrap();
        path(&mut sch, s, &[q, p(q.x(), 5 * IN)], "", FAIL).unwrap();
        assert!(sch.add_unconnect_marks(s, &[p1]).is_err());
    }

    #[test]
    fn deleting_nets_and_segments() {
        let (mut sch, s1) = sch1();
        let s2 = sch.add_sheet("", "").unwrap();
        let r = place(&mut sch, s1, "R", 0, 0);
        let pin = sch.instance_pin_by_name(r, "2").unwrap().id();
        let q = sch.pin_position(pin).unwrap();
        let a = path(&mut sch, s1, &[q, p(q.x() + IN, q.y())], "X", FAIL).unwrap();
        path(&mut sch, s2, &[p(0, 0), p(IN, 0)], "X", FAIL).unwrap();
        let seg1 = sch
            .net_segments(a.net)
            .into_iter()
            .find(|x| x.sheet() == s1)
            .unwrap()
            .id();
        let w = sch.segment(seg1).unwrap().wires()[0];
        find_mut(&mut sch.wires, w).unwrap().locked = true;
        assert!(sch.delete_segment(seg1).is_err());
        find_mut(&mut sch.wires, w).unwrap().locked = false;
        sch.delete_segment(seg1).unwrap();
        assert_eq!(sch.pin_net(pin), None);
        assert!(sch.net(a.net).is_some(), "sheet 2 keeps the net");
        sch.delete_net(a.net).unwrap();
        assert!(sch.nets().is_empty() && sch.wires.is_empty() && sch.segments.is_empty());
        assert_eq!(sch.instance_pins(r).len(), 2, "pins remain");
    }

    #[test]
    fn deleting_an_instance_disconnects_and_keeps_the_rest() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 10 * IN, 0);
        let p1 = sch.instance_pin_by_name(r1, "2").unwrap().id();
        let p2 = sch.instance_pin_by_name(r2, "1").unwrap().id();
        let (a, b) = (sch.pin_position(p1).unwrap(), sch.pin_position(p2).unwrap());
        let res = path(&mut sch, s, &[a, b], "", FAIL).unwrap();
        let free = sch.instance_pin_by_name(r2, "2").unwrap().id();
        sch.add_unconnect_marks(s, &[free]).unwrap();
        sch.delete_instance(r1).unwrap();
        assert_eq!(
            sch.pin_net(p2),
            Some(res.net),
            "the other pin stays connected"
        );
        assert_eq!(sch.net_pins(res.net), [p2]);
        assert!(
            sch.pin_is_unconnect_marked(free),
            "marks of other pins survive"
        );
        sch.delete_instance(r2).unwrap();
        assert!(sch.unconnect_marks().is_empty());
        assert!(sch.net(res.net).is_some(), "the wire keeps the net");
    }

    #[test]
    fn deleting_a_sheet_removes_its_net_pieces_only() {
        let (mut sch, s1) = sch1();
        let s2 = sch.add_sheet("", "").unwrap();
        let a = path(&mut sch, s1, &[p(0, 0), p(IN, 0)], "X", FAIL).unwrap();
        let only = path(&mut sch, s2, &[p(0, 0), p(IN, 0)], "", FAIL).unwrap();
        path(&mut sch, s2, &[p(0, 5 * IN), p(IN, 5 * IN)], "X", FAIL).unwrap();
        sch.delete_sheet(s2).unwrap();
        assert!(sch.net(only.net).is_none());
        assert_eq!(sch.net_segments(a.net).len(), 1);
    }

    #[test]
    fn bus_definitions_and_alias_conflicts() {
        let (mut sch, s) = sch1();
        let d1 = sch.insert_bus_definition(None, "data:d[0..7]").unwrap();
        let d2 = sch.insert_bus_definition(None, "A,B").unwrap();
        let d3 = sch.insert_bus_definition(None, "ctl:a,b").unwrap();
        assert_eq!(sch.bus_definition(d1).unwrap().spec(), "DATA:D[0..7]");
        // Alias setter: anonymous definitions and empty aliases refused, no
        // character rules, taken aliases refused.
        assert!(sch.set_bus_definition_alias(d2, "x").is_err());
        assert_eq!(sch.bus_definition(d2).unwrap().alias(), "");
        assert!(sch.set_bus_definition_alias(d1, "").is_err());
        assert!(sch.set_bus_definition_alias(d1, "ctl").is_err());
        sch.set_bus_definition_alias(d1, "x y;").unwrap();
        assert_eq!(sch.bus_definition(d1).unwrap().alias(), "X Y;");
        // Spec setter: empty refused; stored as given; alias re-derived.
        assert!(sch.set_bus_definition_spec(d1, "").is_err());
        sch.set_bus_definition_spec(d1, "d[0..3]").unwrap();
        assert_eq!(sch.bus_definition(d1).unwrap().alias(), "");
        assert_eq!(sch.bus_definition(d1).unwrap().spec(), "d[0..3]");
        sch.set_bus_definition_spec(d1, "bus:q").unwrap();
        assert_eq!(sch.bus_definition(d1).unwrap().spec(), "BUS:q");
        sch.set_bus_definition_spec(d1, "D[3..1]").unwrap();
        assert_eq!(sch.bus_definition(d1).unwrap().spec(), "D[3..1]");
        assert!(sch.insert_bus_definition(None, "ctl:Q").is_err());
        let b = sch
            .insert_bus(s, "ctl:a,b", &[(p(0, 0), p(IN, 0))])
            .unwrap();
        assert_eq!(find(&sch.busses, b).unwrap().definition(), Some(d3));
        assert!(sch.set_bus_name(b, "D[3..1]").is_err());
        let b2 = sch
            .insert_bus(s, "E[0..1]", &[(p(0, IN), p(IN, IN))])
            .unwrap();
        assert!(sch.set_bus_name(b2, "ctl:b,a").is_err(), "taken");
        sch.set_bus_name(b2, "e[0..1]").unwrap();
        sch.set_bus_name(b2, "f[0..1]").unwrap();
        assert_eq!(find(&sch.busses, b2).unwrap().name(), "F[0..1]");
        assert_eq!(sch.sheet_busses(s).len(), 2);
    }

    #[test]
    fn supply_pins_name_their_net() {
        let (mut sch, s) = sch1();
        place(&mut sch, s, "GND", 0, 0);
        let a = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        assert_eq!(sch.net(a.net).unwrap().name(), "GND");
        // A user-named net joined to it: the supply name ranks higher.
        path(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "VCC",
            FAIL,
        )
        .unwrap();
        let bridge = [p(10 * IN, 0), p(10 * IN, 10 * IN)];
        assert!(path(&mut sch, s, &bridge, "", FAIL).is_err());
        let m = path(&mut sch, s, &bridge, "", MERGE).unwrap();
        assert_eq!(m.net, a.net);
        assert_eq!(m.merged_net_names, ["VCC"]);
        // A second supply symbol on another sheet joins the same net.
        let s2 = sch.add_sheet("", "").unwrap();
        place(&mut sch, s2, "GND", 0, 0);
        let b = path(&mut sch, s2, &[p(0, 0), p(0, 5 * IN)], "", FAIL).unwrap();
        assert_eq!(b.net, a.net);
        assert!(!b.created_net);
    }

    fn pin_of(sch: &Schematic, inst: crate::ids::InstanceId, name: &str) -> PinId {
        sch.instance_pin_by_name(inst, name).unwrap().id()
    }

    #[test]
    fn add_by_pins_routes_two_pins() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 10 * IN, 0);
        let a = pin_of(&sch, r1, "2");
        let b = pin_of(&sch, r2, "1");
        let r = sch.add_by_pins(s, &[a, b], "", None, FAIL).unwrap();
        assert!(r.created_net);
        assert_eq!(sch.pin_net(a), Some(r.net));
        assert_eq!(sch.pin_net(b), Some(r.net));
        // Pins at 2 and 8 inch-tenths face each other: a straight run on y = 0.
        assert!(r.wires.iter().all(|w| {
            let w = sch.wire(*w).unwrap();
            w.start().y() == 0 && w.end().y() == 0
        }));
        let seg = sch.net_segments(r.net)[0].id();
        assert_eq!(sch.segment_total_length(seg), Some(6.0 * f64::from(IN)));
        // Every wire end lies on the 0.1 inch grid anchored at the leftmost pin.
        for w in &r.wires {
            let w = sch.wire(*w).unwrap();
            for p in [w.start(), w.end()] {
                assert_eq!((p.x() - 2 * IN) % IN, 0);
            }
        }
        // Again: they already share the net, nothing changes.
        let before = sch.clone();
        let again = sch.add_by_pins(s, &[b, a], "", None, FAIL).unwrap();
        assert_eq!(again.net, r.net);
        assert!(again.wires.is_empty());
        assert_eq!(sch, before);
    }

    #[test]
    fn add_by_pins_builds_a_tree_with_a_junction() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 10 * IN, 0);
        let r3 = place(&mut sch, s, "R", 5 * IN, -10 * IN);
        let pins = [
            pin_of(&sch, r1, "2"),
            pin_of(&sch, r2, "1"),
            pin_of(&sch, r3, "2"),
        ];
        let r = sch.add_by_pins(s, &pins, "SIG", None, FAIL).unwrap();
        assert_eq!(sch.net(r.net).unwrap().name(), "SIG");
        for p in pins {
            assert_eq!(sch.pin_net(p), Some(r.net));
        }
        assert_eq!(r.junctions.len(), 1, "the third pin joins mid-run");
        assert_eq!(sch.net_segments(r.net).len(), 1);
    }

    #[test]
    fn add_by_pins_reaches_an_existing_net_anywhere() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 0, 10 * IN);
        let a = pin_of(&sch, r1, "2");
        let pa = sch.pin_position(a).unwrap();
        // Pin a's net runs right and then up close to r2.
        let x = path(
            &mut sch,
            s,
            &[pa, p(pa.x() + 3 * IN, pa.y()), p(pa.x() + 3 * IN, 9 * IN)],
            "X",
            FAIL,
        )
        .unwrap();
        let b = pin_of(&sch, r2, "2");
        let r = sch.add_by_pins(s, &[a, b], "", None, FAIL).unwrap();
        assert_eq!(r.net, x.net);
        assert_eq!(sch.pin_net(b), Some(x.net));
        let len: f64 = r.wires.iter().map(|w| sch.wire(*w).unwrap().length()).sum();
        assert!(
            len < 5.0 * f64::from(IN),
            "joined the nearby wire, not pin a"
        );
    }

    #[test]
    fn pin_route_order_prefers_rows_and_sorts_units_by_distance() {
        // Two pins share y = 0 and two share x = 50: a tie goes to rows. The anchor is
        // the leftmost pin (0, 0); the row unit (0,0),(30,0) comes first, then the
        // single pins by distance: (50, 10) at 60 before (50, -40) at 90.
        let pos = [p(50, -40), p(30, 0), p(50, 10), p(0, 0)];
        assert_eq!(pin_route_order(&pos), vec![3, 1, 2, 0]);
    }

    #[test]
    fn pin_route_order_uses_columns_when_more_pins_share_them() {
        // Three pins share x = 10 (sorted by y), only two share a row.
        let pos = [p(10, 30), p(0, 5), p(10, -20), p(10, 5)];
        // Anchor (0, 5): the column unit's nearest pin (10, 5) is at 10.
        assert_eq!(pin_route_order(&pos), vec![1, 2, 3, 0]);
    }

    #[test]
    fn pin_route_order_anchor_and_ties() {
        // Leftmost pins tie on x: the higher one, (0, 10), is the anchor. No row holds
        // two pins, the columns x = 5 and x = 0 hold four: columns win. Units [0, 3]
        // and [1, 2] (each sorted by y); the x = 0 unit is at distance 0, the x = 5
        // unit at 10.
        let pos = [p(5, 5), p(0, 0), p(0, 10), p(5, 15)];
        assert_eq!(pin_route_order(&pos), vec![1, 2, 0, 3]);
        let single = [p(9, 9), p(1, 1), p(3, 7)];
        // All singles, in input order; anchor (1, 1): distances 16, 0, 8.
        assert_eq!(pin_route_order(&single), vec![1, 2, 0]);
    }

    #[test]
    fn add_by_pins_routes_more_than_one_batch() {
        // 12 resistors in a row give 24 pins: two batches of the 20-pin limit.
        let (mut sch, s) = sch1();
        let mut pins = Vec::new();
        for k in 0..12 {
            let r = place(&mut sch, s, "R", 0, -10 * IN * k);
            pins.push(pin_of(&sch, r, "1"));
            pins.push(pin_of(&sch, r, "2"));
        }
        assert!(pins.len() > PIN_ROUTE_BATCH);
        let r = sch.add_by_pins(s, &pins, "", None, FAIL).unwrap();
        for pin in &pins {
            assert_eq!(sch.pin_net(*pin), Some(r.net));
        }
        assert_eq!(sch.net_segments(r.net).len(), 1, "one connected piece");
    }
    #[test]
    fn add_by_pins_refusals() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 40 * IN, 0);
        let a = pin_of(&sch, r1, "2");
        let b = pin_of(&sch, r2, "1");
        assert!(sch.add_by_pins(s, &[a], "", None, FAIL).is_err());
        assert!(sch.add_by_pins(s, &[a, a], "", None, FAIL).is_err());
        // A wall of another net, longer than the search box, blocks every route.
        path(
            &mut sch,
            s,
            &[p(20 * IN, -200 * IN), p(20 * IN, 200 * IN)],
            "WALL",
            FAIL,
        )
        .unwrap();
        let before = sch.clone();
        assert!(sch.add_by_pins(s, &[a, b], "", None, FAIL).is_err());
        assert_eq!(sch, before);
        let c = pin_of(&sch, r1, "1");
        sch.add_unconnect_marks(s, &[c]).unwrap();
        assert!(sch.add_by_pins(s, &[c, a], "", None, FAIL).is_err());
        let s2 = sch.add_sheet("", "").unwrap();
        let r3 = place(&mut sch, s2, "R", 0, 0);
        assert!(
            sch.add_by_pins(s, &[a, pin_of(&sch, r3, "1")], "", None, FAIL)
                .is_err()
        );
    }
}
