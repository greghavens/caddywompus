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
use crate::enums::{
    BendStyles, Fonts, NetMergePolicies, PinDirections, PinLengths, TextAlignments,
};
use crate::error::EcadError;
use crate::ids::{
    BusDefinitionId, BusId, InstanceId, JunctionId, LabelId, ModuleId, NetId, PartId, PinId,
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
                    format!(
                        "points[{at}] would join the bus member name {mine:?} or {name:?} to another name"
                    ),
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
            let member = touching
                .iter()
                .any(|b| BusSpec::parse(&b.name).is_ok_and(|spec| spec.nets().contains(&net.name)));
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
            let w = Wire::new(*a, *b, BUS_WIRE_LAYER);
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

/// Checks a non-empty net name passed to `addByPath` / `addByPins` (§9.1): a space,
/// `;` and `:` are looked for in that order, then control characters (below 0x20,
/// or 0x7F) from left to right (`name.forbidden_char`); then a name that starts with
/// `N$` once ASCII upper-cased is reserved for generated names
/// (`net.reserved_name`). Other Unicode whitespace and the no-connect net's name
/// pass.
pub fn validate_net_name(name: &str) -> Result<(), EcadError> {
    check_name_chars(name, "net")?;
    if name.to_ascii_uppercase().starts_with(GENERATED_NET_PREFIX) {
        return Err(EcadError::caller_kind(
            "net.reserved_name",
            format!("net names starting with {GENERATED_NET_PREFIX} are reserved"),
        ));
    }
    Ok(())
}

/// The forbidden characters of net and port names: a space, `;` and `:` looked for
/// in that order, then control characters (below 0x20, or 0x7F) from left to right.
pub(crate) fn check_name_chars(name: &str, what: &str) -> Result<(), EcadError> {
    let found = [' ', ';', ':']
        .into_iter()
        .find(|c| name.contains(*c))
        .or_else(|| {
            name.chars()
                .find(|c| u32::from(*c) < 0x20 || u32::from(*c) == 0x7F)
        });
    match found {
        Some(c) => Err(EcadError::caller_kind(
            "name.forbidden_char",
            format!("the {what} name {name:?} must not contain {c:?}"),
        )),
        None => Ok(()),
    }
}

/// The rename rules of `Net.name`: not empty, no whitespace, no `;`.
fn check_rename_net_name(name: &str) -> Result<(), EcadError> {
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

/// The path with bend-style corners inserted on legs that change both X and Y; each
/// vertex carries the index of the point it reports failures under (a corner that
/// of the following point).
pub(crate) fn expand_path_indexed(
    points: &[EcadPoint2D],
    bend: BendStyles,
) -> Vec<(EcadPoint2D, usize)> {
    let Some(first) = points.first() else {
        return Vec::new();
    };
    let mut out = vec![(*first, 0)];
    for (i, w) in points.windows(2).enumerate() {
        let (a, b) = ((w[0].x(), w[0].y()), (w[1].x(), w[1].y()));
        for q in bend.wire_points(a, b).into_iter().skip(1) {
            let p = EcadPoint2D::create(q.0, q.1);
            if out.last().map(|l| l.0) != Some(p) {
                out.push((p, i + 1));
            }
        }
    }
    out
}

/// The grid step of `Nets.addByPins`: 0.1 inch.
pub const PIN_ROUTE_GRID: i32 = INCH_01_U;

/// Most cells a routing grid may hold, in either dimension and in total.
pub const PIN_ROUTE_MAX_CELLS: i64 = 160_000;

/// How many attempts (escape distances) a batch makes.
pub const PIN_ESCAPE_ATTEMPTS: i32 = 5;

/// The first snap of an escape point: 0.01 inch.
const PIN_ESCAPE_FINE_SNAP: i64 = 81_280;

/// The margin, in grid cells, around the escape points and routed bodies.
const PIN_ROUTE_MARGIN: i64 = 20;
/// Most pins routed in one `addByPins` batch.
const PIN_ROUTE_BATCH: usize = 20;
/// Half the side of the box around each pin's connection point that belongs to a
/// part's body for the router (about 0.04 inch).
const PIN_BODY_HALO: i64 = 317_000;
/// Half the side of the box around an instance's origin that belongs to its body:
/// 0.02 inch.
const PIN_BODY_ORIGIN_HALO: i64 = 162_560;

/// The order `addByPins` routes its pins in, as indices into `positions`.
///
/// Pins are bucketed by exact y (rows) and by exact x (columns). The direction whose
/// buckets of two or more pins hold more pins wins, rows on a tie; each such bucket is
/// one unit sorted along it (see [`crate::stdsort`] for the order of pins at the same
/// coordinate), every other pin a unit of its own in input order. Units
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
    // Within a bucket, pins at the same coordinate keep input order up to 32
    // pins; larger buckets follow the partitioning sort's order.
    let along = |i: usize| {
        if along_x {
            positions[i].x()
        } else {
            positions[i].y()
        }
    };
    for u in &mut units {
        crate::stdsort::sort_by(u, |a, b| along(*a) < along(*b));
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

/// A grid cell: absolute column and row, `floor(coordinate / 0.1 inch)`.
type Cell = (i64, i64);

/// Rounds `v` to a multiple of `step`, halves away from zero.
fn snap_half_away(v: i64, step: i64) -> i64 {
    let m = (v.abs() + step / 2) / step * step;
    if v < 0 { -m } else { m }
}

/// The unit step of a quarter-turn direction (degrees); `None` for other angles.
fn quarter_step(direction: i32) -> Option<(i64, i64)> {
    match direction.rem_euclid(360) {
        0 => Some((1, 0)),
        90 => Some((0, 1)),
        180 => Some((-1, 0)),
        270 => Some((0, -1)),
        _ => None,
    }
}

/// The escape point of a pin for `attempt` (1..=5): the tip moved away from the
/// symbol along the pin axis by the length's enum value (in internal units) plus
/// `attempt` × 0.1 inch, then both coordinates snapped to 0.01 inch and then to 0.1
/// inch, halves away from zero. A pin that is not at a quarter turn escapes at its
/// tip.
fn escape_point(tip: EcadPoint2D, outward: i32, length: PinLengths, attempt: i32) -> EcadPoint2D {
    let Some((dx, dy)) = quarter_step(outward) else {
        return tip;
    };
    let g = i64::from(PIN_ROUTE_GRID);
    let d = i64::from(length.value()) + i64::from(attempt) * g;
    let snap = |v: i64| snap_half_away(snap_half_away(v, PIN_ESCAPE_FINE_SNAP), g);
    let clamp = |v: i64| i32::try_from(v).unwrap_or(if v < 0 { i32::MIN } else { i32::MAX });
    EcadPoint2D::create(
        clamp(snap(i64::from(tip.x()) + dx * d)),
        clamp(snap(i64::from(tip.y()) + dy * d)),
    )
}

/// The cell holding `p`.
fn cell_of(p: EcadPoint2D) -> Cell {
    let g = i64::from(PIN_ROUTE_GRID);
    (
        i64::from(p.x()).div_euclid(g),
        i64::from(p.y()).div_euclid(g),
    )
}

/// The grid point of cell `c` (its lower-left corner).
fn cell_point(c: Cell) -> EcadPoint2D {
    let g = i64::from(PIN_ROUTE_GRID);
    let clamp = |v: i64| i32::try_from(v).unwrap_or(if v < 0 { i32::MIN } else { i32::MAX });
    EcadPoint2D::create(clamp(c.0 * g), clamp(c.1 * g))
}

/// `a / b` rounded towards negative infinity (`b > 0`).
fn floor_div(a: i64, b: i64) -> i64 {
    a.div_euclid(b)
}

/// `a / b` rounded towards positive infinity (`b > 0`).
fn ceil_div(a: i64, b: i64) -> i64 {
    -(-a).div_euclid(b)
}

/// A closed rectangle in internal units: (xmin, ymin, xmax, ymax).
type UnitRect = (i64, i64, i64, i64);

/// The smallest rectangle holding both `r` and the point (`x`, `y`).
fn rect_with(r: Option<UnitRect>, x: i64, y: i64) -> UnitRect {
    match r {
        None => (x, y, x, y),
        Some((a, b, c, d)) => (a.min(x), b.min(y), c.max(x), d.max(y)),
    }
}

/// Whether the closed rectangle `r` holds the point `p`.
fn rect_holds(r: UnitRect, p: EcadPoint2D) -> bool {
    let (x, y) = (i64::from(p.x()), i64::from(p.y()));
    r.0 <= x && x <= r.2 && r.1 <= y && y <= r.3
}

/// The lattice nodes whose points lie inside the closed rectangle `r`.
fn rect_cells(r: UnitRect) -> CellBox {
    let g = i64::from(PIN_ROUTE_GRID);
    CellBox {
        lo: (ceil_div(r.0, g), ceil_div(r.1, g)),
        hi: (floor_div(r.2, g), floor_div(r.3, g)),
    }
}

/// The lattice nodes whose points lie on the straight wire from `a` to `b`.
fn wire_cells(a: EcadPoint2D, b: EcadPoint2D) -> Vec<Cell> {
    let (ax, ay) = (i64::from(a.x()), i64::from(a.y()));
    let (bx, by) = (i64::from(b.x()), i64::from(b.y()));
    let g = i64::from(PIN_ROUTE_GRID);
    let span = rect_cells((ax.min(bx), ay.min(by), ax.max(bx), ay.max(by)));
    let mut out = Vec::new();
    if span.lo.0 > span.hi.0 || span.lo.1 > span.hi.1 {
        return out;
    }
    let (dx, dy) = (i128::from(bx - ax), i128::from(by - ay));
    for x in span.lo.0..=span.hi.0 {
        for y in span.lo.1..=span.hi.1 {
            let (px, py) = (i128::from(x * g - ax), i128::from(y * g - ay));
            if dx * py == dy * px {
                out.push((x, y));
            }
        }
    }
    out
}

/// An inclusive box of cells.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct CellBox {
    lo: Cell,
    hi: Cell,
}

impl CellBox {
    fn around(cells: impl IntoIterator<Item = Cell>) -> Option<Self> {
        let mut it = cells.into_iter();
        let first = it.next()?;
        let mut b = Self {
            lo: first,
            hi: first,
        };
        for c in it {
            b = b.union(Self { lo: c, hi: c });
        }
        Some(b)
    }

    fn union(self, o: Self) -> Self {
        Self {
            lo: (self.lo.0.min(o.lo.0), self.lo.1.min(o.lo.1)),
            hi: (self.hi.0.max(o.hi.0), self.hi.1.max(o.hi.1)),
        }
    }

    fn grow(self, m: i64) -> Self {
        Self {
            lo: (self.lo.0 - m, self.lo.1 - m),
            hi: (self.hi.0 + m, self.hi.1 + m),
        }
    }

    fn contains(self, c: Cell) -> bool {
        c.0 >= self.lo.0 && c.0 <= self.hi.0 && c.1 >= self.lo.1 && c.1 <= self.hi.1
    }

    /// The cells of `self` that also lie in `clip`.
    fn cells_within(self, clip: Self) -> impl Iterator<Item = Cell> {
        let (x0, x1) = (self.lo.0.max(clip.lo.0), self.hi.0.min(clip.hi.0));
        let (y0, y1) = (self.lo.1.max(clip.lo.1), self.hi.1.min(clip.hi.1));
        (x0..=x1).flat_map(move |x| (y0..=y1).map(move |y| (x, y)))
    }
}

/// A node no route may enter (another part's body, any pin's connection point).
const CELL_BLOCKED: u8 = 1;
/// A node inside the body of a part being routed.
const CELL_OWN_BODY: u8 = 2;
/// A node within one grid step of a body.
const CELL_NEAR_BODY: u8 = 4;
/// A node on a wire of a net the pins do not belong to.
const CELL_FOREIGN_WIRE: u8 = 8;

/// The dense grid of one routing attempt. Row 0 is the top row.
#[derive(Debug)]
struct RouteGrid {
    bounds: CellBox,
    width: i64,
    flags: Vec<u8>,
    /// Terminal nodes of the batch (pin points and escape points on the lattice):
    /// they take no body marks.
    terminal: Vec<bool>,
}

impl RouteGrid {
    /// An empty grid over `bounds`; more than 160 000 cells in a dimension or in
    /// total fails with `net.grid_too_large`.
    fn new(bounds: CellBox) -> Result<Self, EcadError> {
        let width = bounds.hi.0 - bounds.lo.0 + 1;
        let height = bounds.hi.1 - bounds.lo.1 + 1;
        if width > PIN_ROUTE_MAX_CELLS
            || height > PIN_ROUTE_MAX_CELLS
            || width * height > PIN_ROUTE_MAX_CELLS
        {
            return Err(EcadError::caller_kind(
                "net.grid_too_large",
                format!("the routing grid would hold {width} × {height} cells"),
            ));
        }
        let n = usize::try_from(width * height).unwrap_or(0);
        Ok(Self {
            bounds,
            width,
            flags: vec![0; n],
            terminal: vec![false; n],
        })
    }

    fn height(&self) -> i64 {
        self.bounds.hi.1 - self.bounds.lo.1 + 1
    }

    /// The storage index of `c`: rows counted from the top.
    fn index(&self, c: Cell) -> Option<usize> {
        if !self.bounds.contains(c) {
            return None;
        }
        usize::try_from((self.bounds.hi.1 - c.1) * self.width + (c.0 - self.bounds.lo.0)).ok()
    }

    fn cell(&self, i: usize) -> Cell {
        let i = i64::try_from(i).unwrap_or(0);
        (
            self.bounds.lo.0 + i % self.width,
            self.bounds.hi.1 - i / self.width,
        )
    }

    /// Adds `flag` to the node `c`.
    fn mark(&mut self, c: Cell, flag: u8) {
        if let Some(i) = self.index(c) {
            self.flags[i] |= flag;
        }
    }

    fn has(&self, c: Cell, flag: u8) -> bool {
        self.index(c).is_some_and(|i| self.flags[i] & flag != 0)
    }

    fn is_terminal(&self, c: Cell) -> bool {
        self.index(c).is_some_and(|i| self.terminal[i])
    }

    /// Manhattan distance of every cell to the nearest goal (two-pass transform).
    fn distances(&self, goal: &[bool]) -> Vec<i64> {
        let (w, h) = (self.width, self.height());
        let at = |x: i64, y: i64| usize::try_from(y * w + x).unwrap_or(0);
        let mut d: Vec<i64> = goal
            .iter()
            .map(|g| if *g { 0 } else { i64::MAX / 4 })
            .collect();
        for y in 0..h {
            for x in 0..w {
                let mut v = d[at(x, y)];
                if x > 0 {
                    v = v.min(d[at(x - 1, y)] + 1);
                }
                if y > 0 {
                    v = v.min(d[at(x, y - 1)] + 1);
                }
                d[at(x, y)] = v;
            }
        }
        for y in (0..h).rev() {
            for x in (0..w).rev() {
                let mut v = d[at(x, y)];
                if x + 1 < w {
                    v = v.min(d[at(x + 1, y)] + 1);
                }
                if y + 1 < h {
                    v = v.min(d[at(x, y + 1)] + 1);
                }
                d[at(x, y)] = v;
            }
        }
        d
    }
}

/// Neighbour steps in search order: −X, +X, +Y, −Y.
const PIN_ROUTE_STEPS: [(i64, i64); 4] = [(-1, 0), (1, 0), (0, 1), (0, -1)];

/// A search node: estimated total, cost so far, state.
#[derive(Clone, Copy, Debug)]
struct SearchNode {
    f: i128,
    g: i128,
    state: usize,
}

/// A binary min-heap on `f` with the push and pop sequences of the C++ standard
/// library heap algorithms, so nodes of equal `f` leave in the same order.
#[derive(Debug, Default)]
struct StdHeap {
    v: Vec<SearchNode>,
}

impl StdHeap {
    /// `a` ranks below `b` (leaves later).
    fn below(a: &SearchNode, b: &SearchNode) -> bool {
        a.f > b.f
    }

    fn push(&mut self, node: SearchNode) {
        self.v.push(node);
        let hole = self.v.len() - 1;
        self.sift_up(hole, 0, node);
    }

    fn sift_up(&mut self, mut hole: usize, top: usize, node: SearchNode) {
        while hole > top {
            let parent = (hole - 1) / 2;
            if !Self::below(&self.v[parent], &node) {
                break;
            }
            self.v[hole] = self.v[parent];
            hole = parent;
        }
        self.v[hole] = node;
    }

    fn pop(&mut self) -> Option<SearchNode> {
        let len = self.v.len();
        if len > 1 {
            let last = self.v[len - 1];
            self.v[len - 1] = self.v[0];
            self.adjust(len - 1, last);
        }
        self.v.pop()
    }

    /// Moves the hole at the root down to a leaf along the better children, then
    /// sifts `node` up from there, over the first `len` slots.
    fn adjust(&mut self, len: usize, node: SearchNode) {
        let mut hole = 0;
        let mut child = 0;
        while child < (len - 1) / 2 {
            child = 2 * (child + 1);
            if Self::below(&self.v[child], &self.v[child - 1]) {
                child -= 1;
            }
            self.v[hole] = self.v[child];
            hole = child;
        }
        if len.is_multiple_of(2) && child == (len - 2) / 2 {
            child = 2 * (child + 1);
            self.v[hole] = self.v[child - 1];
            hole = child - 1;
        }
        self.sift_up(hole, 0, node);
    }
}

/// The cost weights of a grid of `n` nodes: (length per grid step, turn). The
/// turn weight exceeds every possible sum of small penalties and the length weight
/// every possible sum of turns and small penalties, so one integer compares as
/// (length, turns, penalties).
fn route_weights(n: usize) -> (i128, i128) {
    let n = i128::try_from(n).unwrap_or(i128::MAX / 4);
    let turn = 48 * n + 8;
    (turn * n + 6 * n + 1, turn)
}

/// The cost of each foreign wire node a step jumps over.
const PIN_ROUTE_CROSS_COST: i128 = 2;
/// The cost of entering a node within one step of a body.
const PIN_ROUTE_NEAR_COST: i128 = 4;
/// Entering a node of a routed part's body (second pass) costs this many grid
/// steps of length.
const PIN_ROUTE_OWN_BODY_STEPS: i128 = 50;

/// What a step finds at a node.
enum StepAt {
    /// The step may end here.
    Land,
    /// The step passes over this node and continues in the same direction.
    Jump,
    /// The step may not reach this node.
    Refuse,
}

/// A* from any cell of `from` to any cell of `to`.
///
/// A state is a node with the direction it was entered in; a step never goes
/// straight back. A step moves one node in one of four directions; it passes over
/// nodes on foreign net wires (each costs 2) and ends on the first other node. The
/// start nodes and the goals always take a step; other
/// nodes refuse it when blocked, or when they belong to a routed part's body in
/// the first pass. A step costs its length times the length weight, plus the turn
/// weight when it changes direction, plus the node it ends on: 50 grid steps of
/// length for a routed part's body (second pass) and 4 for a node next to a body.
/// The heap orders by the cost so far plus the length weight times the Manhattan
/// distance to the nearest goal, with no other key.
#[cfg(test)]
fn search_route(
    grid: &RouteGrid,
    from: &[Cell],
    to: &[Cell],
    second_pass: bool,
) -> Option<Vec<Cell>> {
    search_route_landing(grid, from, to, &[], &[], None, None, second_pass)
}

/// The step direction from `a` to `b` when they share a row or column.
fn step_direction(a: Cell, b: Cell) -> Option<usize> {
    let d = ((b.0 - a.0).signum(), (b.1 - a.1).signum());
    if a == b || (d.0 != 0 && d.1 != 0) {
        return None;
    }
    PIN_ROUTE_STEPS.iter().position(|s| *s == d)
}

/// States per node: entered in one of the four directions (0–3), not entered
/// (4), or entered from a point off the node's row and column (5), after which
/// every step turns.
const STATE_SLOTS: usize = 6;

/// [`search_route`] with the extra inputs of the original:
///
/// * `dead_ends`: cells of connections already routed in this batch; a step may
///   end there but the search does not go on from them;
/// * `own_wires`: cells of the existing wires of the routed pins' nets; a step may
///   end there and go on;
/// * `pre_start`: a point before the start (the start pin's tip). When given and
///   different from the single start cell, the search enters the start from it:
///   the start costs its distance from that point in length weights more, and the
///   first step turns unless it continues the same direction;
/// * `post_goal`: a point after the goal (the goal pin's tip). When given and not
///   itself a goal, the search ends there instead: every goal cell gets one extra
///   step to it (its distance in length weights, plus a turn unless it continues
///   the direction the goal was entered in); the point is reached only that way,
///   costs nothing to enter, the heuristic measures the distance to it, and it is
///   left off the returned path.
#[allow(clippy::too_many_arguments)]
fn search_route_landing(
    grid: &RouteGrid,
    from: &[Cell],
    to: &[Cell],
    dead_ends: &[Cell],
    own_wires: &[Cell],
    pre_start: Option<Cell>,
    post_goal: Option<Cell>,
    second_pass: bool,
) -> Option<Vec<Cell>> {
    let n = grid.flags.len();
    let (step_cost, turn_cost) = route_weights(n);
    let mark = |cells: &[Cell]| {
        let mut v = vec![false; n];
        for c in cells {
            if let Some(i) = grid.index(*c) {
                v[i] = true;
            }
        }
        v
    };
    let goal = mark(to);
    let start = mark(from);
    let dead = mark(dead_ends);
    let own = mark(own_wires);
    let post = post_goal.filter(|q| !to.contains(q));
    let h = match post {
        Some(q) => (0..n)
            .map(|j| {
                let c = grid.cell(j);
                (c.0 - q.0).abs() + (c.1 - q.1).abs()
            })
            .collect(),
        None => grid.distances(&goal),
    };
    let at = |j: usize| -> StepAt {
        if start[j] || goal[j] || dead[j] || own[j] {
            return StepAt::Land;
        }
        let f = grid.flags[j];
        if f & CELL_BLOCKED != 0 || (!second_pass && f & CELL_OWN_BODY != 0) {
            StepAt::Refuse
        } else if f & CELL_FOREIGN_WIRE != 0 {
            StepAt::Jump
        } else {
            StepAt::Land
        }
    };
    let node_cost = |j: usize| -> i128 {
        let f = grid.flags[j];
        let mut c = 0;
        if second_pass && f & CELL_OWN_BODY != 0 {
            c += PIN_ROUTE_OWN_BODY_STEPS * step_cost;
        }
        if f & CELL_NEAR_BODY != 0 {
            c += PIN_ROUTE_NEAR_COST;
        }
        c
    };
    let manhattan = |a: Cell, b: Cell| i128::from((a.0 - b.0).abs() + (a.1 - b.1).abs());
    // Whether leaving a node entered in `incoming` towards `next` turns.
    let turns = |incoming: usize, d: Option<usize>| match incoming {
        4 => false,
        5 => true,
        _ => d != Some(incoming),
    };
    let estimate = |j: usize| i128::from(h[j]) * step_cost;
    // The extra final state: the post-goal point reached by its explicit edge.
    let finish = n * STATE_SLOTS;
    let mut best: Vec<Option<i128>> = vec![None; finish + 1];
    let mut parent: Vec<usize> = vec![usize::MAX; finish + 1];
    let mut heap = StdHeap::default();
    for c in from {
        let Some(i) = grid.index(*c) else { continue };
        let (slot, extra) = match pre_start.filter(|p| from.len() == 1 && p != c) {
            Some(p) => (
                step_direction(p, *c).unwrap_or(5),
                manhattan(p, *c) * step_cost,
            ),
            None => (4, 0),
        };
        let s = i * STATE_SLOTS + slot;
        if best[s].is_none() {
            let g = node_cost(i) + extra;
            best[s] = Some(g);
            heap.push(SearchNode {
                f: g + estimate(i),
                g,
                state: s,
            });
        }
    }
    let unwind = |mut s: usize, parent: &Vec<usize>| -> Vec<Cell> {
        let mut stops = Vec::new();
        while s != usize::MAX {
            stops.push(grid.cell(s / STATE_SLOTS));
            s = parent[s];
        }
        stops.reverse();
        let mut cells = vec![stops[0]];
        for w in stops.windows(2) {
            let (dx, dy) = ((w[1].0 - w[0].0).signum(), (w[1].1 - w[0].1).signum());
            let mut c = w[0];
            while c != w[1] {
                c = (c.0 + dx, c.1 + dy);
                cells.push(c);
            }
        }
        cells
    };
    while let Some(node) = heap.pop() {
        if best[node.state].is_some_and(|b| b < node.g) {
            continue;
        }
        if node.state == finish {
            return Some(unwind(parent[finish], &parent));
        }
        let (i, incoming) = (node.state / STATE_SLOTS, node.state % STATE_SLOTS);
        match post {
            None if goal[i] => return Some(unwind(node.state, &parent)),
            Some(q) if goal[i] => {
                let c = grid.cell(i);
                let mut g = node.g + manhattan(c, q) * step_cost;
                if turns(incoming, step_direction(c, q)) {
                    g += turn_cost;
                }
                if best[finish].is_none_or(|b| g < b) {
                    best[finish] = Some(g);
                    parent[finish] = node.state;
                    heap.push(SearchNode {
                        f: g,
                        g,
                        state: finish,
                    });
                }
            }
            _ => {}
        }
        if dead[i] && !start[i] {
            continue;
        }
        let c = grid.cell(i);
        for (d, (dx, dy)) in PIN_ROUTE_STEPS.iter().enumerate() {
            if incoming < 4 && d == incoming ^ 1 {
                continue;
            }
            let mut crossed: i128 = 0;
            let mut k: i64 = 1;
            let landed = loop {
                let Some(j) = grid.index((c.0 + dx * k, c.1 + dy * k)) else {
                    break None;
                };
                match at(j) {
                    StepAt::Land => break Some(j),
                    StepAt::Refuse => break None,
                    StepAt::Jump => {
                        crossed += 1;
                        k += 1;
                    }
                }
            };
            let Some(j) = landed else { continue };
            let mut g =
                node.g + i128::from(k) * step_cost + crossed * PIN_ROUTE_CROSS_COST + node_cost(j);
            if turns(incoming, Some(d)) {
                g += turn_cost;
            }
            let s = j * STATE_SLOTS + d;
            if best[s].is_none_or(|b| g < b) {
                best[s] = Some(g);
                parent[s] = node.state;
                heap.push(SearchNode {
                    f: g + estimate(j),
                    g,
                    state: s,
                });
            }
        }
    }
    None
}

/// The corner points of a cell path: first cell, every turn, last cell.
fn path_corners(path: &[Cell]) -> Vec<EcadPoint2D> {
    let mut corners: Vec<Cell> = path.first().copied().into_iter().collect();
    for w in path.windows(3) {
        if (w[1].0 - w[0].0, w[1].1 - w[0].1) != (w[2].0 - w[1].0, w[2].1 - w[1].1) {
            corners.push(w[1]);
        }
    }
    if path.len() > 1 {
        corners.push(path[path.len() - 1]);
    }
    corners.into_iter().map(cell_point).collect()
}

/// What `addByPins` knows about its pins while routing.
#[derive(Debug)]
struct PinRouteSet {
    tips: Vec<EcadPoint2D>,
    outward: Vec<i32>,
    lengths: Vec<PinLengths>,
    instances: Vec<InstanceId>,
    /// Pins sharing a net form one group: (net, member indices).
    groups: Vec<(Option<NetId>, Vec<usize>)>,
    /// The grid cells of each group's net wires on the sheet.
    net_cells: Vec<Vec<Cell>>,
    /// The nets the pins already belong to.
    involved: Vec<NetId>,
    /// Routing order (indices into `pins`).
    order: Vec<usize>,
}

impl PinRouteSet {
    fn group_of(&self, i: usize) -> usize {
        self.groups
            .iter()
            .position(|(_, m)| m.contains(&i))
            .unwrap_or(0)
    }

    fn rank(&self, i: usize) -> usize {
        self.order
            .iter()
            .position(|o| *o == i)
            .unwrap_or(usize::MAX)
    }
}

/// The routed polylines of one batch and the points where a route joined the tree.
type BatchRoutes = (Vec<Vec<EcadPoint2D>>, Vec<EcadPoint2D>);

impl Schematic {
    /// `Nets.addByPins(pins, netName, netClass, mergePolicy)` on sheet `sheet`
    /// (§9.1).
    ///
    /// Checks, first failure wins: the sheet; the name and class as for `addByPath`;
    /// at least two pins; then pin by pin: its instance lies on this sheet, the pin
    /// belongs to that instance's gate, it is not repeated; then pin by pin: not
    /// marked not-connected, not of direction NC. When all pins already share one
    /// net that net is returned unchanged.
    ///
    /// Routing works on the absolute 0.1 inch grid. Pins are taken in the order of
    /// `pin_route_order`, in batches of 20, each later batch repeating the previous
    /// batch's last pin. Each batch makes up to 5 attempts; attempt `k` moves every
    /// pin's terminal to its escape point (see `escape_point`) and builds a grid
    /// around the escape points and the routed parts' bodies with a margin of 20
    /// cells. Pins and the bodies of other parts are blocked, foreign net wires may
    /// be crossed but not run along, bus wires are free. The closest pair connects
    /// first, then the unconnected pin nearest the tree joins it. Every connection
    /// becomes one polyline (pin tip, escape point, corners, end), checked against
    /// existing nets and then drawn through the `addByPath` vertex machinery with the
    /// call's name, class and policy.
    pub fn add_by_pins(
        &mut self,
        sheet: SheetId,
        pins: &[PinId],
        net_name: &str,
        net_class: Option<i32>,
        policy: NetMergePolicies,
    ) -> Result<NetRouteResult, EcadError> {
        if self.sheet(sheet).is_none() {
            return Err(sheet_not_found());
        }
        let (given, class) = self.check_route_name_and_class(net_name, net_class)?;
        if pins.len() < 2 {
            return Err(EcadError::caller_kind(
                "value.too_few_items",
                "pins needs at least two pins",
            ));
        }
        for (i, p) in pins.iter().enumerate() {
            let on_sheet = self
                .pin(*p)
                .and_then(|x| self.instance(x.instance))
                .is_some_and(|inst| inst.sheet == sheet);
            if !on_sheet {
                return Err(EcadError::caller_kind(
                    "net.instance_not_found",
                    format!("pins[{i}] is not a pin of an instance on this sheet"),
                ));
            }
            if !self.pin_on_its_gate(*p) {
                return Err(EcadError::caller_kind(
                    "net.pin_not_on_instance",
                    format!("pins[{i}] is not a pin of its instance"),
                ));
            }
            if pins[..i].contains(p) {
                return Err(EcadError::caller_kind(
                    "net.pin_twice",
                    format!("pins[{i}] repeats an earlier pin"),
                ));
            }
        }
        for (i, p) in pins.iter().enumerate() {
            let Some(pin) = self.pin(*p) else { continue };
            if self.pin_is_unconnect_marked(*p) {
                return Err(EcadError::caller_kind(
                    "net.pin_has_mark",
                    format!("pins[{i}] is marked as not connected"),
                ));
            }
            if pin.spec.direction == PinDirections::NCPinDirection {
                return Err(EcadError::caller_kind(
                    "net.nc_pin",
                    format!("pins[{i}] takes no connection"),
                ));
            }
        }
        if let Some(net) = self.pin_net(pins[0])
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
        let set = self.pin_route_set(sheet, pins);
        let mut polylines: Vec<Vec<EcadPoint2D>> = Vec::new();
        let mut joins: Vec<EcadPoint2D> = Vec::new();
        let mut from = 0;
        while from < set.order.len() {
            let start = from.saturating_sub(1);
            let end = (start + PIN_ROUTE_BATCH).min(set.order.len());
            let batch = &set.order[start..end];
            let mut last: Option<EcadError> = None;
            let mut done: Option<BatchRoutes> = None;
            for attempt in 1..=PIN_ESCAPE_ATTEMPTS {
                match self.route_pin_batch(sheet, &set, batch, attempt) {
                    Ok(routes) => {
                        done = Some(routes);
                        break;
                    }
                    Err(e) if e.kind() == Some("net.grid_too_large") => {
                        return Err(last.unwrap_or(e));
                    }
                    Err(e) => last = Some(e),
                }
            }
            let Some((lines, points)) = done else {
                return Err(last.unwrap_or_else(|| {
                    EcadError::caller_kind("net.no_route", "no path connects the pins")
                }));
            };
            polylines.extend(lines);
            joins.extend(points);
            from = end;
        }
        self.check_pin_routes(sheet, &set, &polylines)?;
        let paths: Vec<Vec<(EcadPoint2D, usize)>> = polylines
            .iter()
            .map(|l| l.iter().map(|p| (*p, 0)).collect())
            .collect();
        self.route_paths(sheet, &paths, &joins, given, class, policy)
    }

    /// Whether pin `pin` is one of the pins its instance's gate defines.
    fn pin_on_its_gate(&self, pin: PinId) -> bool {
        let Some(p) = self.pin(pin) else {
            return false;
        };
        let Some(inst) = self.instance(p.instance) else {
            return false;
        };
        self.part(inst.part).is_some_and(|part| {
            part.definition
                .gates
                .iter()
                .filter(|g| g.name == inst.gate)
                .any(|g| g.pins.iter().any(|s| s.name == p.spec.name))
        })
    }

    /// Collects tips, directions, groups and the routing order of `pins`.
    fn pin_route_set(&self, sheet: SheetId, pins: &[PinId]) -> PinRouteSet {
        let tips: Vec<EcadPoint2D> = pins
            .iter()
            .map(|p| self.pin_position(*p).unwrap_or_default())
            .collect();
        let mut groups: Vec<(Option<NetId>, Vec<usize>)> = Vec::new();
        for (i, p) in pins.iter().enumerate() {
            let net = self.pin_net(*p);
            match groups.iter_mut().find(|(n, _)| net.is_some() && *n == net) {
                Some(gr) => gr.1.push(i),
                None => groups.push((net, vec![i])),
            }
        }
        let net_cells = groups
            .iter()
            .map(|(net, _)| match net {
                Some(n) => self.net_grid_cells(sheet, *n),
                None => Vec::new(),
            })
            .collect();
        PinRouteSet {
            outward: pins
                .iter()
                .map(|p| self.pin_outward(*p).unwrap_or(0))
                .collect(),
            lengths: pins
                .iter()
                .map(|p| {
                    self.pin(*p)
                        .map_or(PinLengths::PointPinLength, |x| x.spec.length)
                })
                .collect(),
            instances: pins
                .iter()
                .filter_map(|p| self.pin(*p).map(|x| x.instance))
                .collect(),
            involved: groups.iter().filter_map(|(n, _)| *n).collect(),
            groups,
            net_cells,
            order: pin_route_order(&tips),
            tips,
        }
    }

    /// The cells of net `net`'s on-grid, axis-aligned wires on `sheet`.
    fn net_grid_cells(&self, sheet: SheetId, net: NetId) -> Vec<Cell> {
        let mut cells = Vec::new();
        for seg in self
            .segments
            .iter()
            .filter(|s| s.sheet == sheet && s.owner == SegmentOwner::Net(net))
        {
            for w in seg.wires.iter().filter_map(|w| self.wire(*w)) {
                let (a, b) = (cell_of(w.start), cell_of(w.end));
                let on_grid = |p: EcadPoint2D| cell_point(cell_of(p)) == p;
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
    }

    /// The body rectangle of an instance in sheet units: the instance origin
    /// ± 0.02 inch, every pin's connection point ± `PIN_BODY_HALO` and the inner end
    /// of its line, and the frames drawn in its gate symbol.
    fn instance_body_rect(&self, inst: InstanceId) -> Option<UnitRect> {
        let i = self.instance(inst)?;
        let (ox, oy) = (i64::from(i.x), i64::from(i.y));
        let mut r = rect_with(None, ox - PIN_BODY_ORIGIN_HALO, oy - PIN_BODY_ORIGIN_HALO);
        r = rect_with(
            Some(r),
            ox + PIN_BODY_ORIGIN_HALO,
            oy + PIN_BODY_ORIGIN_HALO,
        );
        for p in self.instance_pins(inst) {
            let Some(tip) = self.pin_position(p.id) else {
                continue;
            };
            let (tx, ty) = (i64::from(tip.x()), i64::from(tip.y()));
            r = rect_with(Some(r), tx - PIN_BODY_HALO, ty - PIN_BODY_HALO);
            r = rect_with(Some(r), tx + PIN_BODY_HALO, ty + PIN_BODY_HALO);
            let (dx, dy) = quarter_step(self.pin_outward(p.id).unwrap_or(0)).unwrap_or((0, 0));
            let len = i64::from(p.spec.length.length_units());
            r = rect_with(Some(r), tx - dx * len, ty - dy * len);
        }
        let gate = self
            .part(i.part)
            .and_then(|part| part.definition.gates.iter().find(|g| g.name == i.gate));
        for f in gate.map(|g| g.frames.as_slice()).unwrap_or_default() {
            for (x, y) in [(f.x1, f.y1), (f.x2, f.y2), (f.x1, f.y2), (f.x2, f.y1)] {
                let q = i.transform(x, y);
                r = rect_with(Some(r), i64::from(q.x()), i64::from(q.y()));
            }
        }
        Some(r)
    }

    /// The grid of one attempt for a batch whose terminal points (pin points and
    /// escape points) are `terminals`, whose escape cells are `escapes` and whose
    /// pins belong to the parts `routed`.
    ///
    /// The bounds are the box around the escape cells grown by 20 cells, widened to
    /// hold every body of a routed part grown by 20 cells. A part counts as routed
    /// when it is one of `routed` or its body holds a terminal point. Nodes on wires
    /// of nets the pins do not belong to are foreign wire nodes, unless a bus wire
    /// passes them. Nodes inside the body of any other part are then blocked
    /// (no longer foreign wire nodes); nodes inside the body of a routed part are
    /// marked as such unless blocked; nodes within one grid step of any body
    /// (corners included) are marked as near a body unless blocked. Terminal nodes
    /// take none of these marks. Finally every pin's connection point on the sheet
    /// is blocked.
    fn pin_route_grid(
        &self,
        sheet: SheetId,
        set: &PinRouteSet,
        terminals: &[EcadPoint2D],
        escapes: &[Cell],
        routed: &[PartId],
    ) -> Result<RouteGrid, EcadError> {
        let bodies: Vec<(UnitRect, bool)> = self
            .sheet_instances(sheet)
            .iter()
            .filter_map(|i| {
                let r = self.instance_body_rect(i.id)?;
                let own = routed.contains(&i.part) || terminals.iter().any(|t| rect_holds(r, *t));
                Some((r, own))
            })
            .collect();
        let mut bounds = CellBox::around(escapes.iter().copied())
            .unwrap_or(CellBox {
                lo: (0, 0),
                hi: (0, 0),
            })
            .grow(PIN_ROUTE_MARGIN);
        for (r, own) in &bodies {
            if *own {
                bounds = bounds.union(rect_cells(*r).grow(PIN_ROUTE_MARGIN));
            }
        }
        let mut grid = RouteGrid::new(bounds)?;
        let g = i64::from(PIN_ROUTE_GRID);
        for t in terminals {
            let c = cell_of(*t);
            if cell_point(c) == *t
                && let Some(i) = grid.index(c)
            {
                grid.terminal[i] = true;
            }
        }
        let mut bus_cells: Vec<Cell> = Vec::new();
        for seg in self
            .segments
            .iter()
            .filter(|s| s.sheet == sheet && matches!(s.owner, SegmentOwner::Bus(_)))
        {
            for w in seg.wires.iter().filter_map(|w| self.wire(*w)) {
                bus_cells.extend(wire_cells(w.start, w.end));
            }
        }
        for seg in self.segments.iter().filter(|s| s.sheet == sheet) {
            let SegmentOwner::Net(n) = seg.owner else {
                continue;
            };
            if set.involved.contains(&n) {
                continue;
            }
            for w in seg.wires.iter().filter_map(|w| self.wire(*w)) {
                for c in wire_cells(w.start, w.end) {
                    if !bus_cells.contains(&c) && !grid.is_terminal(c) {
                        grid.mark(c, CELL_FOREIGN_WIRE);
                    }
                }
            }
        }
        for (r, own) in &bodies {
            if *own {
                continue;
            }
            for c in rect_cells(*r).cells_within(bounds) {
                if let Some(i) = grid.index(c)
                    && !grid.terminal[i]
                {
                    grid.flags[i] = CELL_BLOCKED;
                }
            }
        }
        for (r, own) in &bodies {
            if !*own {
                continue;
            }
            for c in rect_cells(*r).cells_within(bounds) {
                if !grid.is_terminal(c) && !grid.has(c, CELL_BLOCKED) {
                    grid.mark(c, CELL_OWN_BODY);
                }
            }
        }
        for (r, _) in &bodies {
            let ring = (r.0 - g, r.1 - g, r.2 + g, r.3 + g);
            for c in rect_cells(ring).cells_within(bounds) {
                if !grid.is_terminal(c) && !grid.has(c, CELL_BLOCKED) {
                    grid.mark(c, CELL_NEAR_BODY);
                }
            }
        }
        for pin in &self.pins {
            if self.pin_sheet(pin.id) == Some(sheet)
                && let Some(p) = self.pin_position(pin.id)
            {
                // Columns count from the left and rows from the top, both truncated:
                // an off-lattice point lands on the node to its upper left.
                let x = floor_div(i64::from(p.x()), g);
                let y = ceil_div(i64::from(p.y()), g);
                grid.mark((x, y), CELL_BLOCKED);
            }
        }
        Ok(grid)
    }

    /// One attempt at one batch: the polylines of its connections and the points
    /// where later connections joined the tree.
    fn route_pin_batch(
        &self,
        sheet: SheetId,
        set: &PinRouteSet,
        batch: &[usize],
        attempt: i32,
    ) -> Result<BatchRoutes, EcadError> {
        let escape = |i: usize| escape_point(set.tips[i], set.outward[i], set.lengths[i], attempt);
        let escapes: Vec<Cell> = batch.iter().map(|i| cell_of(escape(*i))).collect();
        let mut routed: Vec<PartId> = Vec::new();
        for i in batch {
            if let Some(part) = set
                .instances
                .get(*i)
                .and_then(|inst| self.instance(*inst))
                .map(|inst| inst.part)
                && !routed.contains(&part)
            {
                routed.push(part);
            }
        }
        let mut terminals: Vec<EcadPoint2D> = batch.iter().map(|i| set.tips[*i]).collect();
        terminals.extend(batch.iter().map(|i| escape(*i)));
        let grid = self.pin_route_grid(sheet, set, &terminals, &escapes, &routed)?;
        let mut pending: Vec<usize> = Vec::new();
        for i in batch {
            let g = set.group_of(*i);
            if !pending.contains(&g) {
                pending.push(g);
            }
        }
        if pending.len() < 2 {
            return Ok((Vec::new(), Vec::new()));
        }
        let members = |g: usize| -> Vec<usize> {
            set.groups[g]
                .1
                .iter()
                .copied()
                .filter(|m| batch.contains(m))
                .collect()
        };
        // Cells on net wires of the sheet (bus wires free their cells).
        let mut bus_cells: Vec<Cell> = Vec::new();
        let mut net_wire_cells: Vec<Cell> = Vec::new();
        for seg in self.segments.iter().filter(|s| s.sheet == sheet) {
            let cells = seg
                .wires
                .iter()
                .filter_map(|w| self.wire(*w))
                .flat_map(|w| wire_cells(w.start, w.end));
            match seg.owner {
                SegmentOwner::Bus(_) => bus_cells.extend(cells),
                SegmentOwner::Net(_) => net_wire_cells.extend(cells),
            }
        }
        net_wire_cells.retain(|c| !bus_cells.contains(c));
        let on_wire = |c: Cell| net_wire_cells.contains(&c);
        // A pin's terminal cell is its escape, or its tip when the escape is outside
        // the grid, on another pin, or on a net wire the tip is not on.
        let terminal = |m: usize| -> Cell {
            let e = cell_of(escape(m));
            let t = cell_of(set.tips[m]);
            if !grid.bounds.contains(e) || grid.has(e, CELL_BLOCKED) || (on_wire(e) && !on_wire(t))
            {
                t
            } else {
                e
            }
        };
        let targets: Vec<Vec<Cell>> = set
            .groups
            .iter()
            .enumerate()
            .map(|(g, _)| {
                let mut t: Vec<Cell> = members(g).iter().map(|m| terminal(*m)).collect();
                t.extend(set.net_cells[g].iter().copied());
                t.retain(|c| grid.bounds.contains(*c));
                t
            })
            .collect();
        let manhattan = |a: &[Cell], b: &[Cell]| -> i64 {
            a.iter()
                .flat_map(|x| b.iter().map(move |y| (x.0 - y.0).abs() + (x.1 - y.1).abs()))
                .min()
                .unwrap_or(i64::MAX)
        };
        // Cells of the existing wires of the routed pins' nets: steps may end there.
        let own_wires: Vec<Cell> = pending
            .iter()
            .flat_map(|g| set.net_cells[*g].iter().copied())
            .filter(|c| grid.bounds.contains(*c))
            .collect();
        let lead = |g: usize| -> usize {
            members(g)
                .into_iter()
                .min_by_key(|m| set.rank(*m))
                .unwrap_or(set.groups[g].1[0])
        };
        let has_wires = |g: usize| set.net_cells[g].iter().any(|c| grid.bounds.contains(*c));
        // A connection starts on the pin's terminal cell, or, when the pin's net
        // already has wires, on the wire cell nearest the pin's tip (the first of
        // equals in column, then row order).
        let start_cell = |g: usize| -> Cell {
            let tip = cell_of(set.tips[lead(g)]);
            let mut cells: Vec<Cell> = set.net_cells[g]
                .iter()
                .copied()
                .filter(|c| grid.bounds.contains(*c))
                .collect();
            cells.sort_unstable();
            cells.dedup();
            cells
                .into_iter()
                .min_by_key(|c| (c.0 - tip.0).abs() + (c.1 - tip.1).abs())
                .unwrap_or_else(|| terminal(lead(g)))
        };
        // The point before the start and after the goal: the pin's tip, for a pin
        // whose net has no wires yet.
        let tip_sentinel =
            |g: usize| -> Option<Cell> { (!has_wires(g)).then(|| cell_of(set.tips[lead(g)])) };
        // The first connection joins the two batch pins whose escapes are closest
        // (Manhattan; the first such pair in batch order). It runs from one pin to
        // the other's escape and net wires; when only one of the two has net wires,
        // that one is the goal, otherwise the later pin is.
        let mut pair = (set.group_of(batch[0]), set.group_of(batch[1]));
        let mut best = i64::MAX;
        for (x, i) in batch.iter().enumerate() {
            for j in &batch[x + 1..] {
                let (gi, gj) = (set.group_of(*i), set.group_of(*j));
                if gi == gj {
                    continue;
                }
                let d = manhattan(&[cell_of(escape(*i))], &[cell_of(escape(*j))]);
                if d < best {
                    best = d;
                    pair = (gi, gj);
                }
            }
        }
        let (mut first, mut second) = (pair.0, pair.1);
        if has_wires(first) && !has_wires(second) {
            std::mem::swap(&mut first, &mut second);
        }
        let mut tree: Vec<Cell> = Vec::new();
        let mut dead_ends: Vec<Cell> = Vec::new();
        let mut stubbed: Vec<usize> = Vec::new();
        let mut lines = Vec::new();
        let mut joins = Vec::new();
        let mut next = Some((first, targets[second].clone(), second, tip_sentinel(second)));
        loop {
            let (g, goals, joined, post_goal) = match next.take() {
                Some(x) => x,
                None => {
                    if pending.is_empty() {
                        break;
                    }
                    // The pending pin, in batch order, whose escape is nearest the tree.
                    let Some(g) = batch
                        .iter()
                        .map(|m| set.group_of(*m))
                        .filter(|g| pending.contains(g) && !targets[*g].is_empty())
                        .min_by_key(|g| manhattan(&[cell_of(escape(lead(*g)))], &tree))
                    else {
                        return Err(EcadError::caller_kind(
                            "net.no_terminal",
                            "no pin left to route has a terminal inside the grid",
                        ));
                    };
                    (g, tree.clone(), g, None)
                }
            };
            pending.retain(|x| *x != g && *x != joined);
            let from = [start_cell(g)];
            let pre_start = tip_sentinel(g);
            let search = |second_pass: bool| {
                search_route_landing(
                    &grid,
                    &from,
                    &goals,
                    &dead_ends,
                    &own_wires,
                    pre_start,
                    post_goal,
                    second_pass,
                )
            };
            let path = search(false).or_else(|| search(true)).ok_or_else(|| {
                EcadError::caller_kind("net.no_route", "no path connects the pins")
            })?;
            let stub_at = |c: Cell, stubbed: &Vec<usize>| {
                batch
                    .iter()
                    .copied()
                    .find(|m| !stubbed.contains(m) && cell_of(escape(*m)) == c)
            };
            let mut line: Vec<EcadPoint2D> = Vec::new();
            let near = path[0];
            if let Some(m) = stub_at(near, &stubbed) {
                line.push(set.tips[m]);
                stubbed.push(m);
            }
            line.extend(path_corners(&path));
            let far = path[path.len() - 1];
            if let Some(m) = stub_at(far, &stubbed) {
                line.push(set.tips[m]);
                stubbed.push(m);
            }
            line.dedup();
            if !tree.is_empty() {
                joins.push(cell_point(far));
            }
            if line.len() >= 2 {
                lines.push(line);
            }
            if tree.is_empty() {
                tree.extend(targets[first].iter().copied());
                tree.extend(targets[second].iter().copied());
            }
            tree.extend(path.iter().copied());
            tree.extend(targets[g].iter().copied());
            dead_ends.extend(path.iter().copied());
        }
        Ok((lines, joins))
    }

    /// The check before anything is drawn: a polyline vertex other than a pin tip
    /// and off the pins' own nets must not land on anything of an existing net on
    /// the sheet, unless a bus wire passes there.
    fn check_pin_routes(
        &self,
        sheet: SheetId,
        set: &PinRouteSet,
        polylines: &[Vec<EcadPoint2D>],
    ) -> Result<(), EcadError> {
        let on_wire_of = |p: EcadPoint2D, owner: &dyn Fn(SegmentOwner) -> bool| {
            self.segments
                .iter()
                .filter(|s| s.sheet == sheet && owner(s.owner))
                .flat_map(|s| s.wires.iter().filter_map(|w| self.wire(*w)))
                .any(|w| w.touches_end(p) || w.interior(p))
        };
        for p in polylines.iter().flatten() {
            if set.tips.contains(p)
                || on_wire_of(
                    *p,
                    &|o| matches!(o, SegmentOwner::Net(n) if set.involved.contains(&n)),
                )
            {
                continue;
            }
            let taken = self
                .segments
                .iter()
                .filter(|s| s.sheet == sheet && matches!(s.owner, SegmentOwner::Net(_)))
                .any(|s| {
                    s.wires
                        .iter()
                        .filter_map(|w| self.wire(*w))
                        .any(|w| w.touches_end(*p) || w.interior(*p))
                        || s.junctions
                            .iter()
                            .any(|j| self.junction(*j).is_some_and(|j| j.position == *p))
                        || s.labels
                            .iter()
                            .any(|l| self.label(*l).is_some_and(|l| l.position == *p))
                        || s.pins.iter().any(|x| self.pin_position(*x) == Some(*p))
                        || s.ports
                            .iter()
                            .any(|x| self.port_instance_position(*x) == Some(*p))
                });
            if taken && !on_wire_of(*p, &|o| matches!(o, SegmentOwner::Bus(_))) {
                return Err(EcadError::caller_kind(
                    "net.no_route",
                    format!(
                        "the route would touch another net at ({}, {})",
                        p.x(),
                        p.y()
                    ),
                ));
            }
        }
        Ok(())
    }
}

/// The failure for a sheet that is not one of this schematic.
fn sheet_not_found() -> EcadError {
    EcadError::caller_kind(
        "net.sheet_not_found",
        "sheet is not a sheet of this schematic",
    )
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
        // A tee lists both halves: the shortened wire and the split-off piece.
        assert_eq!(tee.split_wires.len(), 2);
        assert_eq!(tee.split_wires[0], first.wires[0]);
        let piece = sch.wire(tee.split_wires[1]).unwrap();
        assert_eq!((piece.start(), piece.end()), (p(5 * IN, 0), p(10 * IN, 0)));
        assert_eq!(sch.wire(first.wires[0]).unwrap().end(), p(5 * IN, 0));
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
        path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "D1", FAIL).unwrap();
        path(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "X",
            FAIL,
        )
        .unwrap();
        // A bus elsewhere does not lift D1: the given name just renames under Merge.
        sch.insert_bus(s, "D[0..3]", &[(p(0, 50 * IN), p(10 * IN, 50 * IN))])
            .unwrap();
        let mut free = sch.clone();
        assert!(path(&mut free, s, &[p(0, 0), p(0, 10 * IN)], "Y", MERGE).is_ok());
        // A bus through D1's wire end makes D1 a bus member name: no join, any policy.
        sch.insert_bus(s, "D[0..3]", &[(p(10 * IN, -5 * IN), p(10 * IN, 5 * IN))])
            .unwrap();
        let before = sch.clone();
        let e = path(&mut sch, s, &[p(0, 0), p(0, 10 * IN)], "Y", MERGE).unwrap_err();
        assert_eq!(e.kind(), Some("net.bus_join"));
        assert_eq!(e.code(), 3);
        let e = path(&mut sch, s, &[p(0, 0), p(0, 10 * IN)], "", MERGE).unwrap_err();
        assert_eq!(e.kind(), Some("net.bus_join"), "against a named net too");
        assert_eq!(sch, before);
    }

    #[test]
    fn class_conflicts_under_fail_policy() {
        let (mut sch, s) = sch1();
        let c = sch.classes_mut().add("power", 0, 0, 0).unwrap();
        // Two generated nets: no name conflict and no class conflict, even under Fail;
        // the class travels with the surviving name.
        let a = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        sch.set_net_class(a.net, c).unwrap();
        path(&mut sch, s, &[p(0, 10 * IN), p(10 * IN, 10 * IN)], "", FAIL).unwrap();
        let m = path(&mut sch, s, &[p(0, 0), p(0, 10 * IN)], "", FAIL).unwrap();
        assert_eq!(sch.net(m.net).unwrap().name(), "N$1");
        assert_eq!(sch.net(m.net).unwrap().net_class(), c);
        assert_eq!(m.merged_net_names, ["N$2"]);
        // Two named nets of different classes: the name conflict is recorded first.
        let x = path(
            &mut sch,
            s,
            &[p(0, 30 * IN), p(10 * IN, 30 * IN)],
            "X",
            FAIL,
        )
        .unwrap();
        sch.set_net_class(x.net, c).unwrap();
        path(
            &mut sch,
            s,
            &[p(0, 40 * IN), p(10 * IN, 40 * IN)],
            "Y",
            FAIL,
        )
        .unwrap();
        let e = path(&mut sch, s, &[p(0, 30 * IN), p(0, 40 * IN)], "", FAIL).unwrap_err();
        assert_eq!(e.kind(), Some("net.merge_name_conflict"));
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
    fn pin_route_order_ties_in_a_long_row_follow_the_partitioning_sort() {
        // 33 pins in one row, odd ones at x = 0 and even ones at x = 10. Up to 32
        // pins equal coordinates keep input order; above that the median-of-three
        // partition reorders them.
        let pos: Vec<EcadPoint2D> = (0..33)
            .map(|i| p(if i % 2 == 0 { 10 } else { 0 }, 0))
            .collect();
        assert_eq!(
            pin_route_order(&pos),
            vec![
                15, 1, 9, 3, 13, 5, 11, 7, 17, 19, 21, 23, 25, 27, 29, 31, 16, 0, 18, 2, 20, 4, 22,
                6, 24, 8, 26, 10, 28, 12, 30, 14, 32
            ]
        );
        let short: Vec<EcadPoint2D> = (0..32)
            .map(|i| p(if i % 2 == 0 { 10 } else { 0 }, 0))
            .collect();
        let expected: Vec<usize> = (0..32)
            .filter(|i| i % 2 == 1)
            .chain((0..32).filter(|i| i % 2 == 0))
            .collect();
        assert_eq!(pin_route_order(&short), expected);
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

    // ------------------------------------------------- addByPath parity rules --

    const HV: BendStyles = BendStyles::HorizontalThenVerticalBendStyle;

    fn kind_of(r: Result<NetRouteResult, EcadError>) -> Option<&'static str> {
        let e = r.unwrap_err();
        assert_eq!(e.code(), 3, "{}", e.text());
        e.kind()
    }

    fn named(
        sch: &mut Schematic,
        s: SheetId,
        pts: &[EcadPoint2D],
        name: &str,
        class: Option<i32>,
        policy: NetMergePolicies,
    ) -> Result<NetRouteResult, EcadError> {
        sch.add_by_path(s, pts, name, class, policy, HV)
    }

    #[test]
    fn path_checks_run_in_their_fixed_order() {
        let (mut sch, s) = sch1();
        let foreign = Schematic::new("x.sch").sheets()[0].id();
        let one = [p(0, 0)];
        assert_eq!(
            kind_of(named(&mut sch, foreign, &one, "A B", Some(-1), FAIL)),
            Some("net.sheet_not_found")
        );
        assert_eq!(
            kind_of(named(&mut sch, s, &one, "A B", Some(-1), FAIL)),
            Some("name.forbidden_char")
        );
        assert_eq!(
            kind_of(named(&mut sch, s, &one, "n$1", Some(-1), FAIL)),
            Some("net.reserved_name")
        );
        assert_eq!(
            kind_of(named(&mut sch, s, &one, "", Some(-1), FAIL)),
            Some("net.unknown_class")
        );
        assert_eq!(
            kind_of(named(&mut sch, s, &[p(700_000_000, 0)], "", None, FAIL)),
            Some("value.too_few_items")
        );
        // Every point is range-checked before any repeat; the first bad index.
        let e = named(
            &mut sch,
            s,
            &[p(0, 0), p(0, 0), p(0, 640_000_001), p(-640_000_001, 0)],
            "",
            None,
            FAIL,
        )
        .unwrap_err();
        assert_eq!(e.kind(), Some("coord.out_of_range"));
        assert!(e.text().contains("points[2]"), "{}", e.text());
        assert!(
            named(&mut sch, s, &[p(0, 640_000_000), p(0, 0)], "", None, FAIL).is_ok(),
            "the limit itself is in range"
        );
        let e = named(
            &mut sch,
            s,
            &[p(0, IN), p(IN, IN), p(IN, IN)],
            "",
            None,
            FAIL,
        )
        .unwrap_err();
        assert_eq!(e.kind(), Some("net.point_twice"));
        assert!(e.text().contains("points[2]"), "{}", e.text());
    }

    #[test]
    fn net_names_refuse_characters_in_a_fixed_order() {
        let text = |name: &str| validate_net_name(name).unwrap_err().text().to_owned();
        // Space before ';' before ':', whatever their positions.
        assert!(text("A:B;C D").contains("' '"));
        assert!(text("A:B;C").contains("';'"));
        assert!(text("A:B").contains("':'"));
        // Then control characters, left to right.
        assert!(text("A\u{7f}B\u{1}").contains("'\\u{7f}'"));
        assert!(text("A\u{1}B\u{7f}").contains("'\\u{1}'"));
        for bad in ["A B", "A;B", "A:B", "A\u{1f}", "\u{7f}"] {
            assert_eq!(
                validate_net_name(bad).unwrap_err().kind(),
                Some("name.forbidden_char"),
                "{bad:?}"
            );
        }
        // Forbidden characters are reported before the reserved prefix.
        assert_eq!(
            validate_net_name("N$ 1").unwrap_err().kind(),
            Some("name.forbidden_char")
        );
        for reserved in ["N$5", "n$5", "N$", "n$x"] {
            assert_eq!(
                validate_net_name(reserved).unwrap_err().kind(),
                Some("net.reserved_name"),
                "{reserved:?}"
            );
        }
        // Other Unicode whitespace, a tab-free name with '$' later, and the
        // no-connect net's name pass.
        for ok in ["A\u{a0}B", "AN$1", NO_CONNECT_NET_NAME, "x\u{2003}y"] {
            assert!(validate_net_name(ok).is_ok(), "{ok:?}");
        }
        let (mut sch, s) = sch1();
        let r = named(&mut sch, s, &[p(0, 0), p(IN, 0)], "a\u{a0}b", None, FAIL).unwrap();
        assert_eq!(sch.net(r.net).unwrap().name(), "A\u{a0}B");
        let r = named(
            &mut sch,
            s,
            &[p(0, IN), p(IN, IN)],
            NO_CONNECT_NET_NAME,
            None,
            FAIL,
        );
        assert!(r.is_ok());
    }

    #[test]
    fn class_numbers_must_name_a_class() {
        let (mut sch, s) = sch1();
        let leg = [p(0, 0), p(IN, 0)];
        for bad in [-1, 1, 16, 99] {
            assert_eq!(
                kind_of(named(&mut sch, s, &leg, "", Some(bad), FAIL)),
                Some("net.unknown_class"),
                "{bad}"
            );
        }
        let c = sch.classes_mut().add("power", 0, 0, 0).unwrap();
        let r = named(&mut sch, s, &leg, "", Some(i32::try_from(c).unwrap()), FAIL).unwrap();
        assert_eq!(sch.net(r.net).unwrap().net_class(), c);
    }

    #[test]
    fn given_names_are_stored_upper_case_and_compared_exactly() {
        let (mut sch, s) = sch1();
        // A net renamed to mixed case is a different name from the upper-cased one.
        let b = named(&mut sch, s, &[p(0, 5 * IN), p(IN, 5 * IN)], "", None, FAIL).unwrap();
        sch.set_net_name(b.net, "Clk").unwrap();
        let a = named(&mut sch, s, &[p(0, 0), p(IN, 0)], "clk", None, FAIL).unwrap();
        assert_eq!(sch.net(a.net).unwrap().name(), "CLK");
        assert!(a.created_net, "CLK is new next to Clk");
        assert_ne!(a.net, b.net);
        let c = named(
            &mut sch,
            s,
            &[p(0, 9 * IN), p(IN, 9 * IN)],
            "clk",
            None,
            FAIL,
        )
        .unwrap();
        assert_eq!(c.net, a.net, "joins CLK, not Clk");
        assert!(!c.created_net);
        assert_eq!(sch.net(b.net).unwrap().name(), "Clk");
        // Generated means exactly `N$`: a net named `n$9` is an ordinary name and
        // conflicts with another name.
        let g = named(
            &mut sch,
            s,
            &[p(0, 20 * IN), p(IN, 20 * IN)],
            "",
            None,
            FAIL,
        )
        .unwrap();
        sch.set_net_name(g.net, "n$9").unwrap();
        named(
            &mut sch,
            s,
            &[p(0, 30 * IN), p(IN, 30 * IN)],
            "Y",
            None,
            FAIL,
        )
        .unwrap();
        assert_eq!(
            kind_of(named(
                &mut sch,
                s,
                &[p(0, 20 * IN), p(0, 30 * IN)],
                "",
                None,
                FAIL
            )),
            Some("net.merge_name_conflict")
        );
    }

    #[test]
    fn bend_corners_are_vertices_reported_under_the_next_point() {
        let (mut sch, s) = sch1();
        let r = place(&mut sch, s, "R", 0, 0);
        let pin = pin_of(&sch, r, "2");
        sch.add_unconnect_marks(s, &[pin]).unwrap();
        // HV corner of the second leg = (end.x, start.y) = the marked pin at (2, 0).
        let e = named(
            &mut sch,
            s,
            &[p(-10 * IN, 10 * IN), p(-10 * IN, 0), p(2 * IN, 10 * IN)],
            "",
            None,
            FAIL,
        )
        .unwrap_err();
        assert_eq!(e.kind(), Some("net.pin_has_mark"));
        assert!(e.text().contains("points[2]"), "{}", e.text());
        // Exact 45° legs stay straight in every style.
        use BendStyles::*;
        for style in [
            StraightBendStyle,
            HorizontalThenVerticalBendStyle,
            VerticalThenHorizontalBendStyle,
            StraightThenDiagonalBendStyle,
            DiagonalThenStraightBendStyle,
        ] {
            let r = sch
                .add_by_path(
                    s,
                    &[p(50 * IN, 0), p(53 * IN, -3 * IN)],
                    "",
                    None,
                    FAIL,
                    style,
                )
                .unwrap();
            assert_eq!(r.wires.len(), 1, "{style:?}");
        }
        let r = sch
            .add_by_path(
                s,
                &[p(0, 50 * IN), p(5 * IN, 52 * IN)],
                "",
                None,
                FAIL,
                VerticalThenHorizontalBendStyle,
            )
            .unwrap();
        assert_eq!(sch.wire(r.wires[0]).unwrap().end(), p(0, 52 * IN));
    }

    #[test]
    fn vertices_are_worked_in_order_and_a_failure_undoes_the_call() {
        let (mut sch, s) = sch1();
        named(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "A", None, FAIL).unwrap();
        named(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "B",
            None,
            FAIL,
        )
        .unwrap();
        let r = place(&mut sch, s, "R", 30 * IN, 0);
        let pin = pin_of(&sch, r, "1");
        sch.add_unconnect_marks(s, &[pin]).unwrap();
        let pts = [p(0, 0), p(0, 10 * IN), p(28 * IN, 10 * IN), p(28 * IN, 0)];
        let before = sch.clone();
        // The conflict at points[1] stops the call before the marked pin at points[3].
        let e = named(&mut sch, s, &pts, "", None, FAIL).unwrap_err();
        assert_eq!(e.kind(), Some("net.merge_name_conflict"));
        assert!(e.text().contains("points[1]"), "{}", e.text());
        // Resolved by a given name, the walk goes on to the pin and fails there.
        let e = named(&mut sch, s, &pts, "C", None, MERGE).unwrap_err();
        assert_eq!(e.kind(), Some("net.pin_has_mark"));
        assert!(e.text().contains("points[3]"), "{}", e.text());
        assert_eq!(sch, before, "nothing of the failed calls remains");
    }

    #[test]
    fn revisiting_the_path_splits_its_own_wire_with_a_dot() {
        let (mut sch, s) = sch1();
        let r = path(
            &mut sch,
            s,
            &[
                p(0, 0),
                p(10 * IN, 0),
                p(10 * IN, 5 * IN),
                p(5 * IN, 5 * IN),
                p(5 * IN, 0),
            ],
            "",
            FAIL,
        )
        .unwrap();
        assert!(r.created_net);
        assert_eq!(sch.net_segments(r.net).len(), 1);
        // Four legs plus the piece split off the first one, all new and on the path.
        assert_eq!(r.wires.len(), 5);
        assert!(r.split_wires.is_empty());
        let first = sch.wire(r.wires[0]).unwrap();
        assert_eq!((first.start(), first.end()), (p(0, 0), p(5 * IN, 0)));
        let piece = sch.wire(r.wires[4]).unwrap();
        assert_eq!((piece.start(), piece.end()), (p(5 * IN, 0), p(10 * IN, 0)));
        assert_eq!(r.junctions.len(), 1);
        assert_eq!(
            sch.junction(r.junctions[0]).unwrap().position(),
            p(5 * IN, 0)
        );
    }

    #[test]
    fn only_vertices_connect() {
        let (mut sch, s) = sch1();
        let r = place(&mut sch, s, "R", 5 * IN, 0);
        let x = path(
            &mut sch,
            s,
            &[p(12 * IN, 0), p(12 * IN, -5 * IN)],
            "X",
            FAIL,
        )
        .unwrap();
        let y = path(
            &mut sch,
            s,
            &[p(15 * IN, -5 * IN), p(15 * IN, 5 * IN)],
            "Y",
            FAIL,
        )
        .unwrap();
        // The leg runs over a pin, a wire end and a crossing wire: none connects.
        let a = path(&mut sch, s, &[p(0, 0), p(20 * IN, 0)], "", FAIL).unwrap();
        assert!(sch.net_pins(a.net).is_empty());
        assert_eq!(sch.pin_net(pin_of(&sch, r, "1")), None);
        assert_eq!(sch.nets().len(), 3);
        assert!(sch.net(x.net).is_some() && sch.net(y.net).is_some());
        assert!(a.split_wires.is_empty() && a.junctions.is_empty());
        assert_eq!(sch.net_segments(y.net)[0].wires().len(), 1, "Y not split");
    }

    #[test]
    fn a_pin_wins_over_a_wire_and_a_wire_over_a_port() {
        let (mut sch, s) = sch1();
        // Q's wire ends where a pin will sit.
        let q = path(&mut sch, s, &[p(2 * IN, -5 * IN), p(2 * IN, 0)], "Q", FAIL).unwrap();
        let r = place(&mut sch, s, "R", 0, 0);
        let pin = pin_of(&sch, r, "2");
        // The bare pin is taken; Q's wire there is neither joined nor split.
        let a = path(&mut sch, s, &[p(2 * IN, 0), p(2 * IN, 5 * IN)], "P", FAIL).unwrap();
        assert_eq!(sch.pin_net(pin), Some(a.net));
        assert_ne!(a.net, q.net);
        assert!(a.split_wires.is_empty());
        // Now the pin is connected: its net is the contact, Q's wire is ignored.
        let b = path(&mut sch, s, &[p(9 * IN, 9 * IN), p(2 * IN, 0)], "", FAIL).unwrap();
        assert_eq!(b.net, a.net);
        assert!(b.merged_net_names.is_empty());
        assert!(sch.net(q.net).is_some());
        // A port tip counts only when no wire is there.
        let m = sch.add_module("amp", "", None, None).unwrap();
        sch.add_port(
            m,
            "IN",
            crate::enums::PortBorderSides::RightBorderSide,
            0,
            crate::enums::PortDirections::IOPortDirection,
        )
        .unwrap();
        let mi = sch
            .add_module_instance(s, m, p(100 * IN, 0), "", 0.0, "")
            .unwrap();
        let tip = sch
            .port_instance_position(sch.module_instance_ports(mi)[0].id())
            .unwrap();
        sch.delete_module_instance(mi).unwrap();
        let w = path(&mut sch, s, &[p(tip.x(), tip.y() + 5 * IN), tip], "W", FAIL).unwrap();
        let mi = sch
            .add_module_instance(s, m, p(100 * IN, 0), "", 0.0, "")
            .unwrap();
        let pi = sch.module_instance_ports(mi)[0].id();
        let c = path(&mut sch, s, &[p(tip.x() + 5 * IN, tip.y()), tip], "", FAIL).unwrap();
        assert_eq!(c.net, w.net);
        assert_eq!(
            sch.port_instance_net(pi),
            None,
            "the wire won over the port"
        );
        // A bare port tip is taken but gives no name.
        let mi2 = sch
            .add_module_instance(s, m, p(200 * IN, 0), "", 0.0, "")
            .unwrap();
        let pi2 = sch.module_instance_ports(mi2)[0].id();
        let tip2 = sch.port_instance_position(pi2).unwrap();
        let d = path(
            &mut sch,
            s,
            &[p(tip2.x() + 5 * IN, tip2.y()), tip2],
            "",
            FAIL,
        )
        .unwrap();
        assert_eq!(sch.port_instance_net(pi2), Some(d.net));
        assert!(
            sch.net(d.net)
                .unwrap()
                .name()
                .starts_with(GENERATED_NET_PREFIX)
        );
    }

    #[test]
    fn only_bare_pins_are_checked_mark_before_nc() {
        let (mut sch, s) = sch1();
        let nc1 = place(&mut sch, s, "NC", 0, 0);
        let pin1 = sch.instance_pins(nc1)[0].id();
        sch.add_unconnect_marks(s, &[pin1]).unwrap();
        let e = path(&mut sch, s, &[p(0, 5 * IN), p(0, 0)], "", FAIL).unwrap_err();
        assert_eq!(
            e.kind(),
            Some("net.pin_has_mark"),
            "the mark is checked first"
        );
        assert!(e.text().contains("points[1]"));
        let nc2 = place(&mut sch, s, "NC", 20 * IN, 0);
        let pin2 = sch.instance_pins(nc2)[0].id();
        let e = path(&mut sch, s, &[p(20 * IN, 0), p(20 * IN, 5 * IN)], "", FAIL).unwrap_err();
        assert_eq!(e.kind(), Some("net.nc_pin"));
        assert!(e.text().contains("points[0]"));
        // An NC pin that already has a net is never refused.
        let n = path(&mut sch, s, &[p(40 * IN, 0), p(40 * IN, 5 * IN)], "", FAIL).unwrap();
        let seg = sch.net_segments(n.net)[0].id();
        find_mut(&mut sch.segments, seg).unwrap().pins.push(pin2);
        let ok = path(&mut sch, s, &[p(20 * IN, -5 * IN), p(20 * IN, 0)], "", FAIL).unwrap();
        assert_eq!(ok.net, n.net);
    }

    #[test]
    fn vertices_inside_wires_join_or_split_by_owner() {
        let (mut sch, s) = sch1();
        // Same net, separate segment: the segments join and the name stays.
        let n = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "N", FAIL).unwrap();
        path(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "N",
            FAIL,
        )
        .unwrap();
        assert_eq!(sch.net_segments(n.net).len(), 2);
        let j = path(&mut sch, s, &[p(5 * IN, 0), p(5 * IN, 10 * IN)], "", FAIL).unwrap();
        assert_eq!(j.net, n.net);
        assert_eq!(sch.net_segments(n.net).len(), 1);
        assert!(j.merged_net_names.is_empty());
        assert_eq!(j.split_wires.len(), 4, "both wires and both pieces");
        // Same net, same segment: split, no merge.
        let k = path(
            &mut sch,
            s,
            &[
                p(2 * IN, 0),
                p(2 * IN, -5 * IN),
                p(3 * IN, -5 * IN),
                p(3 * IN, 0),
            ],
            "",
            FAIL,
        )
        .unwrap();
        assert_eq!(k.net, n.net);
        assert_eq!(sch.net_segments(n.net).len(), 1);
        assert_eq!(
            k.split_wires.len(),
            3,
            "split at both ends: two halves and a piece"
        );
        // Another net's wire: that net joins and its wire is split.
        let a = path(&mut sch, s, &[p(0, 20 * IN), p(10 * IN, 20 * IN)], "", FAIL).unwrap();
        let t = path(
            &mut sch,
            s,
            &[p(5 * IN, 30 * IN), p(5 * IN, 20 * IN)],
            "",
            FAIL,
        )
        .unwrap();
        assert_eq!(t.net, a.net);
        assert_eq!(t.split_wires.len(), 2);
        assert_eq!(t.junctions.len(), 1);
    }

    #[test]
    fn a_wire_along_an_existing_one_stays_separate() {
        let (mut sch, s) = sch1();
        let a = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        let b = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        assert_eq!(b.net, a.net);
        assert_eq!(sch.net_segments(a.net)[0].wires().len(), 2);
        let old = sch.wire(a.wires[0]).unwrap();
        assert_eq!((old.start(), old.end()), (p(0, 0), p(10 * IN, 0)));
        assert!(b.split_wires.is_empty());
        assert_eq!(b.wires.len(), 1);
        // Two ends meet at each point: no dot.
        assert!(b.junctions.is_empty());
    }

    #[test]
    fn new_wires_are_straight_continuous_six_mil_on_layer_91() {
        let (mut sch, s) = sch1();
        let r = path(&mut sch, s, &[p(10 * IN, 0), p(0, 0)], "", FAIL).unwrap();
        let w = sch.wire(r.wires[0]).unwrap();
        assert_eq!(w.layer(), NET_WIRE_LAYER);
        assert_eq!(w.layer(), 91);
        assert_eq!(w.width(), 48_768);
        assert!(w.is_straight());
        assert_eq!(w.curve(), 0);
        assert_eq!(w.style(), WireStyle::Continuous);
        assert_eq!(
            (w.start(), w.end()),
            (p(10 * IN, 0), p(0, 0)),
            "from the earlier point"
        );
        let b = sch
            .insert_bus(s, "D[0..1]", &[(p(0, 50 * IN), p(IN, 50 * IN))])
            .unwrap();
        let bus_wire = sch.bus_segments(b)[0].wires()[0];
        assert_eq!(sch.wire(bus_wire).unwrap().layer(), BUS_WIRE_LAYER);
    }

    #[test]
    fn result_lists_follow_their_rules() {
        let (mut sch, s) = sch1();
        // An old dot on a leg of the new path is listed.
        let a = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        let t = path(&mut sch, s, &[p(5 * IN, 0), p(5 * IN, 5 * IN)], "", FAIL).unwrap();
        let dot = t.junctions[0];
        let u = path(&mut sch, s, &[p(5 * IN, -5 * IN), p(5 * IN, 0)], "", FAIL).unwrap();
        assert_eq!(u.junctions, [dot], "old dot listed, not duplicated");
        assert_eq!(u.net, a.net);
        // Merged names sorted ascending; a renamed survivor lists its old name;
        // created when the final name is new.
        named(
            &mut sch,
            s,
            &[p(0, 20 * IN), p(10 * IN, 20 * IN)],
            "B",
            None,
            FAIL,
        )
        .unwrap();
        let m = named(&mut sch, s, &[p(0, 20 * IN), p(0, 0)], "Z", None, MERGE).unwrap();
        assert_eq!(m.merged_net_names, ["B", "N$1"]);
        assert!(m.created_net);
        assert_eq!(sch.net(m.net).unwrap().name(), "Z");
        // Renaming back to an existing name is not a creation.
        let again = named(
            &mut sch,
            s,
            &[p(0, 40 * IN), p(IN, 40 * IN)],
            "Z",
            None,
            FAIL,
        )
        .unwrap();
        assert!(!again.created_net);
        assert!(again.merged_net_names.is_empty());
    }

    #[test]
    fn junction_dots_follow_the_auto_junction_preference() {
        assert!(Schematic::new("d.sch").auto_junction(), "on by default");
        let (mut sch, s) = sch1();
        sch.set_auto_junction(false);
        path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        let off = path(&mut sch, s, &[p(5 * IN, 0), p(5 * IN, 5 * IN)], "", FAIL).unwrap();
        assert!(off.junctions.is_empty() && sch.junctions().is_empty());
        sch.set_auto_junction(true);
        assert!(sch.auto_junction());
        // A pin counts: the pin and two wire ends make three.
        let r = place(&mut sch, s, "R", 0, 30 * IN);
        let pin = pin_of(&sch, r, "2");
        let q = sch.pin_position(pin).unwrap();
        path(&mut sch, s, &[q, p(q.x(), q.y() + 5 * IN)], "", FAIL).unwrap();
        let two = path(&mut sch, s, &[q, p(q.x() + 5 * IN, q.y())], "", FAIL).unwrap();
        assert_eq!(two.junctions.len(), 1);
        assert_eq!(sch.junction(two.junctions[0]).unwrap().position(), q);
        // The final pass removes a dot at a path point left with two connections.
        let lone = path(&mut sch, s, &[p(0, 60 * IN), p(10 * IN, 60 * IN)], "", FAIL).unwrap();
        let j = sch.add_junction(s, p(10 * IN, 60 * IN)).unwrap();
        let mut kept = sch.clone();
        let ext = path(
            &mut sch,
            s,
            &[p(10 * IN, 60 * IN), p(20 * IN, 60 * IN)],
            "",
            FAIL,
        )
        .unwrap();
        assert_eq!(ext.net, lone.net);
        assert!(sch.junction(j).is_none(), "removed");
        // With the preference off nothing is removed either.
        kept.set_auto_junction(false);
        path(
            &mut kept,
            s,
            &[p(10 * IN, 60 * IN), p(20 * IN, 60 * IN)],
            "",
            FAIL,
        )
        .unwrap();
        assert!(kept.junction(j).is_some());
    }

    #[test]
    fn supply_segments_keep_their_name_at_the_supply_level() {
        let (mut sch, s) = sch1();
        place(&mut sch, s, "GND", 0, 0);
        // The given name beats the bare supply pin only with Merge.
        assert_eq!(
            kind_of(named(
                &mut sch,
                s,
                &[p(0, 0), p(10 * IN, 0)],
                "PWR",
                None,
                FAIL
            )),
            Some("net.rename_existing")
        );
        let pwr = named(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "PWR", None, MERGE).unwrap();
        assert_eq!(sch.net(pwr.net).unwrap().name(), "PWR");
        named(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "SIG",
            None,
            FAIL,
        )
        .unwrap();
        // PWR holds a supply pin: level 3 beats the plain name SIG under Merge.
        let mut merged = sch.clone();
        let m = path(
            &mut merged,
            s,
            &[p(10 * IN, 0), p(10 * IN, 10 * IN)],
            "",
            MERGE,
        )
        .unwrap();
        assert_eq!(merged.net(m.net).unwrap().name(), "PWR");
        assert_eq!(m.merged_net_names, ["SIG"]);
        // A bus touching PWR's wire end (PWR not a member) rules the supply level out:
        // two plain names of one level now refuse without a given name.
        sch.insert_bus(s, "D[0..1]", &[(p(10 * IN, -5 * IN), p(10 * IN, 0))])
            .unwrap();
        let e = path(
            &mut sch,
            s,
            &[p(10 * IN, 0), p(10 * IN, 10 * IN)],
            "",
            MERGE,
        )
        .unwrap_err();
        assert_eq!(e.kind(), Some("net.merge_name_conflict"));
    }

    #[test]
    fn bus_members_never_join_and_rename_existing_is_its_own_conflict() {
        let (mut sch, s) = sch1();
        named(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "D0", None, FAIL).unwrap();
        named(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "D1",
            None,
            FAIL,
        )
        .unwrap();
        sch.insert_bus(s, "D[0..3]", &[(p(10 * IN, -5 * IN), p(10 * IN, 15 * IN))])
            .unwrap();
        let bridge = [p(0, 0), p(0, 10 * IN)];
        assert_eq!(
            kind_of(named(&mut sch, s, &bridge, "", None, MERGE)),
            Some("net.bus_bus_join")
        );
        assert_eq!(
            kind_of(named(&mut sch, s, &bridge, "Z", None, MERGE)),
            Some("net.bus_join"),
            "even against the given name"
        );
        // A bus member name refuses even a generated name.
        let g = path(&mut sch, s, &[p(0, 30 * IN), p(5 * IN, 30 * IN)], "", FAIL).unwrap();
        assert_eq!(
            kind_of(path(&mut sch, s, &[p(0, 30 * IN), p(0, 0)], "", MERGE)),
            Some("net.bus_join")
        );
        assert!(sch.net(g.net).is_some());
        // The given name against an ordinary name: rename-existing under Fail.
        named(
            &mut sch,
            s,
            &[p(50 * IN, 0), p(60 * IN, 0)],
            "A",
            None,
            FAIL,
        )
        .unwrap();
        assert_eq!(
            kind_of(named(
                &mut sch,
                s,
                &[p(50 * IN, 0), p(50 * IN, 5 * IN)],
                "Q",
                None,
                FAIL
            )),
            Some("net.rename_existing")
        );
        let r = named(
            &mut sch,
            s,
            &[p(50 * IN, 0), p(50 * IN, 5 * IN)],
            "Q",
            None,
            MERGE,
        )
        .unwrap();
        assert_eq!(sch.net(r.net).unwrap().name(), "Q");
        // The given name against a generated name renames under Fail too.
        let n = path(&mut sch, s, &[p(70 * IN, 0), p(80 * IN, 0)], "", FAIL).unwrap();
        let old = sch.net(n.net).unwrap().name().to_owned();
        let r = named(
            &mut sch,
            s,
            &[p(70 * IN, 0), p(70 * IN, 5 * IN)],
            "R",
            None,
            FAIL,
        )
        .unwrap();
        assert_eq!(r.net, n.net);
        assert_eq!(r.merged_net_names, [old]);
    }

    #[test]
    fn merge_settles_only_what_its_rules_allow() {
        let (mut sch, s) = sch1();
        named(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "A", None, FAIL).unwrap();
        named(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "B",
            None,
            FAIL,
        )
        .unwrap();
        let bridge = [p(0, 0), p(0, 10 * IN)];
        assert_eq!(
            kind_of(named(&mut sch, s, &bridge, "", None, FAIL)),
            Some("net.merge_name_conflict")
        );
        assert_eq!(
            kind_of(named(&mut sch, s, &bridge, "", None, MERGE)),
            Some("net.merge_name_conflict"),
            "same level without a given name"
        );
        let r = named(&mut sch, s, &bridge, "C", None, MERGE).unwrap();
        assert_eq!(sch.net(r.net).unwrap().name(), "C");
        assert_eq!(r.merged_net_names, ["A", "B"]);
    }

    #[test]
    fn generated_names_take_the_lowest_unused_number() {
        let (mut sch, s) = sch1();
        let a = path(&mut sch, s, &[p(0, 0), p(IN, 0)], "", FAIL).unwrap();
        let b = path(&mut sch, s, &[p(0, 5 * IN), p(IN, 5 * IN)], "", FAIL).unwrap();
        path(&mut sch, s, &[p(0, 10 * IN), p(IN, 10 * IN)], "", FAIL).unwrap();
        sch.set_net_name(b.net, "Q").unwrap();
        let c = path(&mut sch, s, &[p(0, 15 * IN), p(IN, 15 * IN)], "", FAIL).unwrap();
        assert_eq!(sch.net(c.net).unwrap().name(), "N$2");
        // The number counts, not the text: N$01 uses 1.
        sch.set_net_name(a.net, "N$01").unwrap();
        let d = path(&mut sch, s, &[p(0, 20 * IN), p(IN, 20 * IN)], "", FAIL).unwrap();
        assert_eq!(sch.net(d.net).unwrap().name(), "N$4");
    }

    #[test]
    fn the_survivor_follows_the_level_and_the_given_name() {
        let (mut sch, s) = sch1();
        let g = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        let x = named(
            &mut sch,
            s,
            &[p(0, 10 * IN), p(10 * IN, 10 * IN)],
            "X",
            None,
            FAIL,
        )
        .unwrap();
        // No given name: the later, strictly higher net survives.
        let mut a = sch.clone();
        let r = path(&mut a, s, &[p(0, 0), p(0, 10 * IN)], "", FAIL).unwrap();
        assert_eq!(r.net, x.net);
        // A given name: the first touched net survives, renamed.
        let mut b = sch.clone();
        let r = named(&mut b, s, &[p(0, 0), p(0, 10 * IN)], "Z", None, MERGE).unwrap();
        assert_eq!(r.net, g.net);
        assert_eq!(b.net(g.net).unwrap().name(), "Z");
        // Equal levels: the earliest touched survives.
        let h = path(&mut sch, s, &[p(0, 20 * IN), p(10 * IN, 20 * IN)], "", FAIL).unwrap();
        let r = path(&mut sch, s, &[p(10 * IN, 20 * IN), p(10 * IN, 0)], "", FAIL).unwrap();
        assert_eq!(r.net, h.net);
        assert!(sch.net(g.net).is_none());
    }

    #[test]
    fn renaming_into_an_untouched_name_merges_the_two_nets() {
        let (mut sch, s) = sch1();
        let c = sch.classes_mut().add("power", 0, 0, 0).unwrap();
        let vcc = named(
            &mut sch,
            s,
            &[p(0, 50 * IN), p(10 * IN, 50 * IN)],
            "VCC",
            None,
            FAIL,
        )
        .unwrap();
        let n3 = path(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "", FAIL).unwrap();
        sch.set_net_class(n3.net, c).unwrap();
        let old = sch.net(n3.net).unwrap().name().to_owned();
        let r = place(&mut sch, s, "R", 20 * IN, 20 * IN);
        let pin = pin_of(&sch, r, "1");
        let tip = sch.pin_position(pin).unwrap();
        let m = named(&mut sch, s, &[tip, p(5 * IN, 0)], "VCC", None, FAIL).unwrap();
        assert_eq!(m.net, vcc.net);
        assert_eq!(sch.net_segments(vcc.net).len(), 2);
        assert!(sch.net(n3.net).is_none());
        assert_eq!(m.merged_net_names, [old]);
        assert!(!m.created_net);
        // The resolved class (the touched net's) is re-applied to VCC.
        assert_eq!(sch.net(vcc.net).unwrap().net_class(), c);
        // Touching nothing with an existing name joins that net with its class.
        let free = named(
            &mut sch,
            s,
            &[p(90 * IN, 0), p(91 * IN, 0)],
            "VCC",
            None,
            FAIL,
        )
        .unwrap();
        assert_eq!(free.net, vcc.net);
        assert_eq!(sch.net(vcc.net).unwrap().net_class(), c);
    }

    #[test]
    fn the_net_class_travels_with_the_name_or_is_given() {
        let (mut sch, s) = sch1();
        let c = sch.classes_mut().add("power", 0, 0, 0).unwrap();
        let ci = i32::try_from(c).unwrap();
        let a = named(&mut sch, s, &[p(0, 0), p(10 * IN, 0)], "A", None, FAIL).unwrap();
        assert_eq!(sch.net(a.net).unwrap().net_class(), 0, "class 0 by default");
        // A given class that differs from the connected net's class fails under Fail.
        let before = sch.clone();
        assert_eq!(
            kind_of(named(
                &mut sch,
                s,
                &[p(0, 0), p(0, 5 * IN)],
                "",
                Some(ci),
                FAIL
            )),
            Some("net.class_differs")
        );
        assert_eq!(sch, before);
        // The same class is no conflict.
        assert!(named(&mut sch, s, &[p(0, 0), p(0, 5 * IN)], "", Some(0), FAIL).is_ok());
        // Merge applies the given class.
        let m = named(
            &mut sch,
            s,
            &[p(10 * IN, 0), p(10 * IN, 5 * IN)],
            "",
            Some(ci),
            MERGE,
        )
        .unwrap();
        assert_eq!(sch.net(m.net).unwrap().net_class(), c);
        // Without a given class the class of the net whose name wins is kept.
        let g = path(&mut sch, s, &[p(0, 20 * IN), p(10 * IN, 20 * IN)], "", FAIL).unwrap();
        let j = path(&mut sch, s, &[p(0, 20 * IN), p(0, 0)], "", FAIL).unwrap();
        assert_eq!(j.net, a.net);
        assert!(sch.net(g.net).is_none());
        assert_eq!(sch.net(a.net).unwrap().net_class(), c);
        // A new net with a given class.
        let n = named(
            &mut sch,
            s,
            &[p(0, 40 * IN), p(IN, 40 * IN)],
            "",
            Some(ci),
            FAIL,
        )
        .unwrap();
        assert_eq!(sch.net(n.net).unwrap().net_class(), c);
    }

    #[test]
    fn nothing_drawn_fails_as_create_failed() {
        let (mut sch, s) = sch1();
        let e = sch.route_paths(s, &[], &[], None, None, FAIL).unwrap_err();
        assert_eq!(e.kind(), Some("net.create_failed"));
    }
    #[test]
    fn add_by_pins_checks_run_in_their_fixed_order() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 40 * IN, 0);
        let a = pin_of(&sch, r1, "2");
        let b = pin_of(&sch, r2, "1");
        let c = pin_of(&sch, r1, "1");
        sch.add_unconnect_marks(s, &[c]).unwrap();
        let foreign = Schematic::new("x.sch").sheets()[0].id();
        let kind = |sch: &mut Schematic, sheet, pins: &[PinId], name: &str, class| {
            sch.add_by_pins(sheet, pins, name, class, FAIL)
                .unwrap_err()
                .kind()
        };
        assert_eq!(
            kind(&mut sch, foreign, &[a], "A B", Some(-1)),
            Some("net.sheet_not_found")
        );
        assert_eq!(
            kind(&mut sch, s, &[a], "A B", Some(-1)),
            Some("name.forbidden_char")
        );
        assert_eq!(
            kind(&mut sch, s, &[a], "N$2", Some(-1)),
            Some("net.reserved_name")
        );
        assert_eq!(
            kind(&mut sch, s, &[a], "", Some(-1)),
            Some("net.unknown_class")
        );
        assert_eq!(
            kind(&mut sch, s, &[a], "", None),
            Some("value.too_few_items")
        );
        // Pin rows: instance on the sheet, pin of its gate, not repeated; all rows
        // before any mark or NC check.
        let s2 = sch.add_sheet("", "").unwrap();
        let r3 = place(&mut sch, s2, "R", 0, 0);
        let far = pin_of(&sch, r3, "1");
        assert_eq!(
            kind(&mut sch, s, &[c, far], "", None),
            Some("net.instance_not_found")
        );
        assert_eq!(
            kind(&mut sch, s, &[c, a, a], "", None),
            Some("net.pin_twice")
        );
        let mut odd = sch.clone();
        odd.pins.iter_mut().find(|x| x.id == b).unwrap().spec.name = "9".into();
        assert_eq!(
            kind(&mut odd, s, &[c, b], "", None),
            Some("net.pin_not_on_instance")
        );
        assert_eq!(
            kind(&mut sch, s, &[a, c], "", None),
            Some("net.pin_has_mark")
        );
        let nc = place(&mut sch, s, "NC", 80 * IN, 0);
        let ncp = sch.instance_pins(nc)[0].id();
        assert_eq!(kind(&mut sch, s, &[a, ncp], "", None), Some("net.nc_pin"));
        // Pins already sharing a net: that net, untouched, name and class ignored.
        let first = sch.add_by_pins(s, &[a, b], "", None, FAIL).unwrap();
        let before = sch.clone();
        let again = sch.add_by_pins(s, &[b, a], "OTHER", Some(0), FAIL).unwrap();
        assert_eq!(again.net, first.net);
        assert!(again.wires.is_empty() && !again.created_net);
        assert_eq!(sch, before);
    }

    #[test]
    fn escape_points_follow_the_pin_axis_and_snap_twice() {
        let inch = 10 * i64::from(IN);
        let at = |x: f64, y: f64| {
            EcadPoint2D::create(
                i32::try_from((x * inch as f64).round() as i64).unwrap(),
                i32::try_from((y * inch as f64).round() as i64).unwrap(),
            )
        };
        let long = PinLengths::LongPinLength;
        // Tip (2.05, 1.00) escaping towards -X with a long pin: the length adds its
        // enum value (3 units), then two snaps.
        assert_eq!(escape_point(at(2.05, 1.0), 180, long, 1), at(2.0, 1.0));
        assert_eq!(escape_point(at(2.05, 1.0), 180, long, 2), at(1.9, 1.0));
        assert_eq!(
            escape_point(at(1.0, 1.0), 0, PinLengths::PointPinLength, 1),
            at(1.1, 1.0)
        );
        assert_eq!(escape_point(at(1.0, 1.0), 90, long, 3), at(1.0, 1.3));
        assert_eq!(escape_point(at(1.0, -1.0), 270, long, 5), at(1.0, -1.5));
        // Not a quarter turn: the tip itself, unsnapped.
        assert_eq!(escape_point(at(2.05, 1.0), 45, long, 1), at(2.05, 1.0));
        // Halves round away from zero, on both sides of zero.
        assert_eq!(snap_half_away(406_400, 812_800), 812_800);
        assert_eq!(snap_half_away(-406_400, 812_800), -812_800);
        assert_eq!(snap_half_away(406_399, 812_800), 0);
        assert_eq!(snap_half_away(-40_640, 81_280), -81_280);
    }

    #[test]
    fn grid_cells_are_absolute_with_row_zero_on_top() {
        assert_eq!(cell_of(p(0, 0)), (0, 0));
        assert_eq!(cell_of(p(IN - 1, -1)), (0, -1), "floor, not rounding");
        assert_eq!(cell_of(p(-IN, 3 * IN)), (-1, 3));
        let grid = RouteGrid::new(CellBox {
            lo: (-2, -1),
            hi: (3, 4),
        })
        .unwrap();
        assert_eq!(grid.index((-2, 4)), Some(0), "top-left first");
        assert_eq!(grid.index((3, 4)), Some(5));
        assert_eq!(grid.index((-2, 3)), Some(6), "next row is lower");
        assert_eq!(grid.index((-2, -1)), Some(30));
        assert_eq!(grid.cell(30), (-2, -1));
        assert_eq!(grid.index((4, 0)), None);
        // More than 160 000 cells in a dimension or in total.
        let too = |w: i64, h: i64| {
            RouteGrid::new(CellBox {
                lo: (0, 0),
                hi: (w - 1, h - 1),
            })
            .map(|_| ())
            .unwrap_err()
            .kind()
        };
        assert_eq!(too(400, 401), Some("net.grid_too_large"));
        assert_eq!(too(160_001, 1), Some("net.grid_too_large"));
        assert_eq!(too(1, 160_001), Some("net.grid_too_large"));
        assert!(
            RouteGrid::new(CellBox {
                lo: (0, 0),
                hi: (399, 399)
            })
            .is_ok()
        );
    }

    #[test]
    fn the_search_heap_pops_ties_like_the_standard_heap() {
        let mut heap = StdHeap::default();
        for (state, f) in [(0, 5), (1, 3), (2, 3), (3, 1), (4, 3)] {
            heap.push(SearchNode { f, g: 0, state });
        }
        let order: Vec<usize> = std::iter::from_fn(|| heap.pop()).map(|n| n.state).collect();
        assert_eq!(order, [3, 2, 4, 1, 0]);
    }

    fn open_grid() -> RouteGrid {
        RouteGrid::new(CellBox {
            lo: (-20, -20),
            hi: (40, 40),
        })
        .unwrap()
    }

    fn turns(path: &[Cell]) -> usize {
        path.windows(3)
            .filter(|w| (w[1].0 - w[0].0, w[1].1 - w[0].1) != (w[2].0 - w[1].0, w[2].1 - w[1].1))
            .count()
    }

    #[test]
    fn the_point_before_the_start_makes_a_straight_first_step_cheaper() {
        let grid = open_grid();
        let goals = [(3, 0), (0, 3)];
        let run = |pre| {
            search_route_landing(&grid, &[(0, 0)], &goals, &[], &[], pre, None, false).unwrap()
        };
        // Entered from (-1, 0) the start continues along +x; from (0, -1) along +y.
        assert_eq!(*run(Some((-1, 0))).last().unwrap(), (3, 0));
        assert_eq!(*run(Some((0, -1))).last().unwrap(), (0, 3));
        // The point before the start is not part of the path.
        assert_eq!(run(Some((-1, 0)))[0], (0, 0));
        // Equal to the start it is ignored.
        assert_eq!(
            run(Some((0, 0))),
            search_route_landing(&grid, &[(0, 0)], &goals, &[], &[], None, None, false).unwrap()
        );
    }

    #[test]
    fn the_point_after_the_goal_picks_the_goal_it_continues_through() {
        let grid = open_grid();
        // Goals (3, 3) and (5, 0) are both ends of a path from (0, 0); the point
        // after them is (6, 0): through (5, 0) it is one straight step on, through
        // (3, 3) six cells and a turn away.
        let goals = [(3, 3), (5, 0)];
        let path = search_route_landing(
            &grid,
            &[(0, 0)],
            &goals,
            &[],
            &[],
            None,
            Some((6, 0)),
            false,
        )
        .unwrap();
        assert_eq!(*path.last().unwrap(), (5, 0));
        assert!(!path.contains(&(6, 0)));
        assert_eq!(turns(&path), 0);
        // A point after the goal that is itself a goal is ignored.
        let same = search_route_landing(
            &grid,
            &[(0, 0)],
            &[(4, 0)],
            &[],
            &[],
            None,
            Some((4, 0)),
            false,
        )
        .unwrap();
        assert_eq!(*same.last().unwrap(), (4, 0));
    }

    #[test]
    fn routed_cells_end_steps_and_own_net_wires_carry_them() {
        // A wall of blocked nodes at x = 2 except at (2, 0).
        let mut grid = open_grid();
        for y in -20..=40 {
            if y != 0 {
                grid.mark((2, y), CELL_BLOCKED);
            }
        }
        // Through the gap a path exists.
        assert!(
            search_route_landing(&grid, &[(0, 0)], &[(4, 0)], &[], &[], None, None, false)
                .is_some()
        );
        // When the gap is a routed cell, a step may end there but nothing goes on.
        assert!(
            search_route_landing(
                &grid,
                &[(0, 0)],
                &[(4, 0)],
                &[(2, 0)],
                &[],
                None,
                None,
                false
            )
            .is_none()
        );
        // A cell of the pins' own net wires takes the step and the search goes on.
        let path = search_route_landing(
            &grid,
            &[(0, 0)],
            &[(4, 0)],
            &[],
            &[(2, 0)],
            None,
            None,
            false,
        )
        .unwrap();
        assert!(path.contains(&(2, 0)));
        // A goal on a foreign wire node is a landing point, not a jump.
        let mut wire = open_grid();
        wire.mark((1, 0), CELL_FOREIGN_WIRE);
        let path =
            search_route_landing(&wire, &[(0, 0)], &[(1, 0)], &[], &[], None, None, false).unwrap();
        assert_eq!(
            path,
            [(0, 0), (1, 0)],
            "the goal itself always takes the step"
        );
    }

    #[test]
    fn route_weights_order_length_then_turns_then_penalties() {
        // 61 × 61 nodes: the turn weight is 48N + 8, the step weight T·N + 6N + 1.
        let n = 61 * 61;
        let (step, turn) = route_weights(n);
        assert_eq!(turn, 48 * 3721 + 8);
        assert_eq!(step, turn * 3721 + 6 * 3721 + 1);
        // Every node crossed, every node near a body, a turn at every node: still
        // less than one step, and all small penalties less than one turn.
        let n = i128::try_from(n).unwrap();
        assert!(n * turn + n * (PIN_ROUTE_CROSS_COST + PIN_ROUTE_NEAR_COST) < step);
        assert!(n * (PIN_ROUTE_CROSS_COST + PIN_ROUTE_NEAR_COST) < turn);
    }

    #[test]
    fn the_search_prefers_length_then_turns_then_penalties() {
        let grid = open_grid();
        // Shortest, then the fewest turns.
        for t in [(3, 3), (-3, 3), (3, -3), (-3, -3)] {
            let path = search_route(&grid, &[(0, 0)], &[t], false).unwrap();
            assert_eq!(path.len(), 7, "{path:?}");
            assert_eq!(turns(&path), 1, "{path:?}");
        }
        // Two goals at the same distance on either side: −X is tried first.
        let either = search_route(&grid, &[(0, 0)], &[(2, 0), (-2, 0)], false).unwrap();
        assert_eq!(either, [(0, 0), (-1, 0), (-2, 0)]);
        // Two ways into the same state with equal length and turns through a
        // corridor: the one with fewer near-body penalties is kept.
        let corridor = || {
            let mut g = open_grid();
            for x in -20..=40 {
                for y in -20..=40 {
                    let open =
                        (x == 0 && (-2..=2).contains(&y)) || (y == 0 && (0..=4).contains(&x));
                    if !open {
                        g.mark((x, y), CELL_BLOCKED);
                    }
                }
            }
            g
        };
        let plain = search_route(&corridor(), &[(0, 2), (0, -2)], &[(4, 0)], false).unwrap();
        let first = plain[0];
        let mut near = corridor();
        near.mark((0, first.1.signum()), CELL_NEAR_BODY);
        let path = search_route(&near, &[(0, 2), (0, -2)], &[(4, 0)], false).unwrap();
        assert_eq!(path[0], (0, -first.1), "{plain:?} then {path:?}");
        assert_eq!(path.len(), plain.len());
    }

    #[test]
    fn steps_jump_over_foreign_wire_nodes_and_never_stop_on_them() {
        // A crossing wire: the straight route passes over it.
        let mut cross = open_grid();
        for y in -2..=2 {
            cross.mark((2, y), CELL_FOREIGN_WIRE);
        }
        let path = search_route(&cross, &[(0, 0)], &[(4, 0)], false).unwrap();
        assert_eq!(path, [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)]);
        // A wire along the way: one straight step passes all of its nodes.
        let mut along = open_grid();
        for x in 1..=3 {
            along.mark((x, 0), CELL_FOREIGN_WIRE);
        }
        let path = search_route(&along, &[(0, 0)], &[(4, 0)], false).unwrap();
        assert_eq!(path, [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)]);
        // A route cannot turn on a wire node: to reach (2, 2) from (0, 0) past a
        // wire covering x = 2 below y = 2, the turn happens off the wire.
        let mut wall = open_grid();
        for y in -20..=1 {
            wall.mark((2, y), CELL_FOREIGN_WIRE);
        }
        let path = search_route(&wall, &[(0, 0)], &[(2, 2)], false).unwrap();
        assert!(path.iter().all(|c| c.0 != 2 || c.1 >= 2), "{path:?}");
        // A blocked node ends a jump: no edge through it.
        let mut stop = open_grid();
        for y in -20..=40 {
            stop.mark((1, y), CELL_FOREIGN_WIRE);
            stop.mark((2, y), CELL_BLOCKED);
        }
        assert!(search_route(&stop, &[(0, 0)], &[(4, 0)], true).is_none());
        // A goal on a wire takes a step, other wire nodes do not: walled in so that
        // the only way out of (0, 0) is +X onto the wire column x = 1.
        let mut end = open_grid();
        for y in -20..=40 {
            end.mark((1, y), CELL_FOREIGN_WIRE);
            end.mark((2, y), CELL_BLOCKED);
            end.mark((-1, y), CELL_BLOCKED);
            if y != 0 {
                end.mark((0, y), CELL_BLOCKED);
            }
        }
        assert!(search_route(&end, &[(0, 0)], &[(1, 2)], false).is_none());
        let path = search_route(&end, &[(0, 0)], &[(1, 0)], false).unwrap();
        assert_eq!(path, [(0, 0), (1, 0)]);
        // Terminal nodes are not landing places of their own.
        let i = end.index((1, 0)).unwrap();
        end.terminal[i] = true;
        assert!(search_route(&end, &[(0, 0)], &[(1, 2)], false).is_none());
    }

    #[test]
    fn routed_bodies_are_refused_first_then_cost_fifty_steps() {
        let mut body = open_grid();
        for y in -20..=40 {
            body.mark((2, y), CELL_OWN_BODY);
        }
        assert!(search_route(&body, &[(0, 0)], &[(4, 0)], false).is_none());
        let path = search_route(&body, &[(0, 0)], &[(4, 0)], true).unwrap();
        assert_eq!(path.len(), 5);
        // Three body nodes straight on (150 steps) lose to a 10-step detour over one.
        let mut thick = open_grid();
        for y in -20..=40 {
            thick.mark((2, y), CELL_OWN_BODY);
            if y < 5 {
                thick.mark((1, y), CELL_OWN_BODY);
                thick.mark((3, y), CELL_OWN_BODY);
            }
        }
        let path = search_route(&thick, &[(0, 0)], &[(4, 0)], true).unwrap();
        let crossings = path
            .iter()
            .filter(|c| thick.has(**c, CELL_OWN_BODY))
            .count();
        assert_eq!(crossings, 1, "{path:?}");
        // One body node (50 steps) beats a 60-step detour round its column.
        let mut far = open_grid();
        for y in -20..=29 {
            far.mark((2, y), CELL_OWN_BODY);
        }
        let path = search_route(&far, &[(0, 0)], &[(4, 0)], true).unwrap();
        assert_eq!(path.len(), 5, "straight through the body: {path:?}");
        for y in -20..=40 {
            body.mark((2, y), CELL_BLOCKED);
        }
        assert!(search_route(&body, &[(0, 0)], &[(4, 0)], true).is_none());
    }

    #[test]
    fn bodies_are_closed_boxes_mapped_to_the_nodes_inside() {
        let (mut sch, s) = sch1();
        // A resistor (pins at ±0.2 inch) at (1.0, 1.0) inch, turned upright.
        let r = place(&mut sch, s, "R", 10 * IN, 10 * IN);
        sch.set_instance_angle(r, 90.0).unwrap();
        let rect = sch.instance_body_rect(r).unwrap();
        let (x, y) = (i64::from(10 * IN), i64::from(10 * IN));
        let (two, halo) = (i64::from(2 * IN), PIN_BODY_HALO);
        assert_eq!(rect, (x - halo, y - two - halo, x + halo, y + two + halo));
        assert_eq!(
            rect_cells(rect),
            CellBox {
                lo: (10, 8),
                hi: (10, 12)
            }
        );
        let g = i64::from(IN);
        assert_eq!(
            rect_cells((rect.0 - g, rect.1 - g, rect.2 + g, rect.3 + g)),
            CellBox {
                lo: (9, 7),
                hi: (11, 13)
            }
        );
        // In a grid: another part's body is blocked, its ring (corners included)
        // is near; pin points are blocked.
        let set = sch.pin_route_set(s, &[]);
        let grid = sch.pin_route_grid(s, &set, &[], &[(0, 0)], &[]).unwrap();
        assert!(grid.has((10, 9), CELL_BLOCKED));
        assert!(!grid.has((10, 9), CELL_NEAR_BODY));
        assert!(grid.has((9, 7), CELL_NEAR_BODY) && grid.has((11, 13), CELL_NEAR_BODY));
        assert!(grid.flags[grid.index((12, 10)).unwrap()] == 0);
        // As a routed part: its body nodes are own body and near, its pins blocked.
        let part = sch.instance(r).unwrap().part;
        let grid = sch
            .pin_route_grid(s, &set, &[], &[(0, 0)], &[part])
            .unwrap();
        assert!(grid.has((10, 9), CELL_OWN_BODY) && grid.has((10, 9), CELL_NEAR_BODY));
        assert!(grid.has((10, 8), CELL_BLOCKED));
        // A part whose body holds a terminal point counts as routed, and the
        // terminal node itself takes no mark.
        let t = p(10 * IN, 10 * IN);
        let grid = sch.pin_route_grid(s, &set, &[t], &[(0, 0)], &[]).unwrap();
        assert!(grid.has((10, 9), CELL_OWN_BODY));
        assert_eq!(grid.flags[grid.index((10, 10)).unwrap()], 0);
    }

    #[test]
    fn crossing_a_foreign_wire_is_allowed_and_bus_cells_are_free() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 10 * IN, 0);
        let (a, b) = (pin_of(&sch, r1, "2"), pin_of(&sch, r2, "1"));
        let wall = path(
            &mut sch,
            s,
            &[p(5 * IN, -200 * IN), p(5 * IN, 200 * IN)],
            "WALL",
            FAIL,
        )
        .unwrap();
        let mut crossed = sch.clone();
        let r = crossed.add_by_pins(s, &[a, b], "", None, FAIL).unwrap();
        assert_ne!(r.net, wall.net, "a crossing does not connect");
        assert!(
            r.wires
                .iter()
                .all(|w| crossed.wire(*w).unwrap().start().y() == 0)
        );
        // A foreign wire along the straight run: one step passes all of its nodes, so
        // the straight route is kept and the foreign net stays apart.
        let mut along = sch.clone();
        let f = path(&mut along, s, &[p(4 * IN, 0), p(6 * IN, 0)], "F", FAIL).unwrap();
        let r = along.add_by_pins(s, &[a, b], "", None, FAIL).unwrap();
        assert!(
            r.wires
                .iter()
                .all(|w| along.wire(*w).unwrap().start().y() == 0)
        );
        assert_ne!(r.net, f.net);
        assert_eq!(along.nets().len(), 3, "F stays its own net");
        // Bus wires are free: their nodes are no foreign wire nodes.
        let mut bus = sch.clone();
        path(
            &mut bus,
            s,
            &[p(4 * IN, 5 * IN), p(6 * IN, 5 * IN)],
            "G",
            FAIL,
        )
        .unwrap();
        bus.insert_bus(s, "D[0..1]", &[(p(4 * IN, 5 * IN), p(5 * IN, 5 * IN))])
            .unwrap();
        let set = bus.pin_route_set(s, &[a, b]);
        let grid = bus.pin_route_grid(s, &set, &[], &[(0, 0)], &[]).unwrap();
        assert!(!grid.has((4, 5), CELL_FOREIGN_WIRE) && !grid.has((5, 5), CELL_FOREIGN_WIRE));
        assert!(grid.has((6, 5), CELL_FOREIGN_WIRE));
    }

    #[test]
    fn other_bodies_block_every_attempt() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 40 * IN, 0);
        let (a, b) = (pin_of(&sch, r1, "2"), pin_of(&sch, r2, "1"));
        // A column of upright resistors covers x = 20 over the whole grid height.
        for k in -5..=5 {
            let w = place(&mut sch, s, "R", 20 * IN, 5 * IN * k);
            sch.set_instance_angle(w, 90.0).unwrap();
        }
        let before = sch.clone();
        let e = sch.add_by_pins(s, &[a, b], "", None, FAIL).unwrap_err();
        assert_eq!(e.kind(), Some("net.no_route"));
        assert_eq!(sch, before);
    }

    #[test]
    fn a_later_attempt_moves_the_escape_one_step_further() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 10 * IN, 0);
        let (a, b) = (pin_of(&sch, r1, "2"), pin_of(&sch, r2, "1"));
        // Upright resistors wall in the first escape point (3, 0) of pin a.
        for (x, y) in [(3, 3), (3, -3), (4, 0)] {
            let w = place(&mut sch, s, "R", x * IN, y * IN);
            sch.set_instance_angle(w, 90.0).unwrap();
        }
        let r = sch.add_by_pins(s, &[a, b], "", None, FAIL).unwrap();
        let ends: Vec<(EcadPoint2D, EcadPoint2D)> = r
            .wires
            .iter()
            .map(|w| {
                let w = sch.wire(*w).unwrap();
                (w.start(), w.end())
            })
            .collect();
        assert!(ends.contains(&(p(2 * IN, 0), p(4 * IN, 0))), "{ends:?}");
        assert!(ends.contains(&(p(6 * IN, 0), p(8 * IN, 0))), "{ends:?}");
    }

    #[test]
    fn a_too_large_first_grid_fails_and_bounds_are_per_batch() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 420 * IN, 420 * IN);
        let e = sch
            .add_by_pins(
                s,
                &[pin_of(&sch, r1, "2"), pin_of(&sch, r2, "1")],
                "",
                None,
                FAIL,
            )
            .unwrap_err();
        assert_eq!(e.kind(), Some("net.grid_too_large"));
        // Ten resistors along a diagonal to (200, 200) and one at (400, 400): one
        // box around all would exceed the limit, the two batch boxes do not.
        let (mut sch, s) = sch1();
        let mut pins = Vec::new();
        for k in 0..10 {
            let r = place(&mut sch, s, "R", 22 * IN * k, 22 * IN * k);
            pins.push(pin_of(&sch, r, "1"));
            pins.push(pin_of(&sch, r, "2"));
        }
        let r = place(&mut sch, s, "R", 390 * IN, 390 * IN);
        pins.push(pin_of(&sch, r, "1"));
        let r = sch.add_by_pins(s, &pins, "", None, FAIL).unwrap();
        for pin in &pins {
            assert_eq!(sch.pin_net(*pin), Some(r.net));
        }
    }

    #[test]
    fn an_escape_on_a_foreign_wire_falls_back_to_the_tip() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 10 * IN, 0);
        let (a, b) = (pin_of(&sch, r1, "2"), pin_of(&sch, r2, "1"));
        // A foreign wire through pin a's escape point (3, 0) for every attempt, not
        // through its tip: the connection starts on the tip instead, so no vertex
        // lands on the foreign wire and the foreign net stays apart.
        path(
            &mut sch,
            s,
            &[p(3 * IN, -100 * IN), p(3 * IN, 100 * IN)],
            "F",
            FAIL,
        )
        .unwrap();
        let f = sch.net_by_name("F").unwrap().id;
        let r = sch.add_by_pins(s, &[a, b], "", None, FAIL).unwrap();
        assert_ne!(r.net, f);
        assert_eq!(sch.pin_net(a), Some(r.net));
        assert_eq!(sch.pin_net(b), Some(r.net));
        for w in &r.wires {
            let w = sch.wire(*w).unwrap();
            assert!(w.start != p(3 * IN, 0) && w.end != p(3 * IN, 0));
        }
    }

    #[test]
    fn connections_are_polylines_with_tip_stubs_and_dots() {
        let (mut sch, s) = sch1();
        let inch = 10 * IN;
        // P1, P2 escape towards +X from (1.0, 1.0) and (1.0, 2.0); P3 towards −X
        // from (3.0, 1.5).
        let r1 = place(&mut sch, s, "R", 8 * IN, inch);
        let r2 = place(&mut sch, s, "R", 8 * IN, 2 * inch);
        let r3 = place(&mut sch, s, "R", 32 * IN, 15 * IN);
        let pins = [
            pin_of(&sch, r1, "2"),
            pin_of(&sch, r2, "2"),
            pin_of(&sch, r3, "1"),
        ];
        assert_eq!(sch.pin_position(pins[2]), Some(p(30 * IN, 15 * IN)));
        let r = sch.add_by_pins(s, &pins, "", None, FAIL).unwrap();
        let seg = sch.net_segments(r.net)[0];
        assert_eq!(sch.net_segments(r.net).len(), 1);
        assert_eq!(seg.wires().len(), 6);
        assert_eq!(seg.junctions().len(), 1);
        assert_eq!(
            sch.junction(seg.junctions()[0]).unwrap().position(),
            p(11 * IN, 15 * IN)
        );
        let ends: Vec<(EcadPoint2D, EcadPoint2D)> = seg
            .wires()
            .iter()
            .map(|w| {
                let w = sch.wire(*w).unwrap();
                (w.start(), w.end())
            })
            .collect();
        // The first connection starts at P1's tip; P3's starts at its tip.
        assert_eq!(ends[0], (p(10 * IN, 10 * IN), p(11 * IN, 10 * IN)));
        assert!(
            ends.contains(&(p(30 * IN, 15 * IN), p(29 * IN, 15 * IN))),
            "{ends:?}"
        );
        assert!(
            ends.contains(&(p(29 * IN, 15 * IN), p(11 * IN, 15 * IN))),
            "{ends:?}"
        );
    }

    #[test]
    fn a_stub_stays_its_own_wire_when_collinear() {
        let (mut sch, s) = sch1();
        let r1 = place(&mut sch, s, "R", 0, 0);
        let r2 = place(&mut sch, s, "R", 10 * IN, 0);
        let (a, b) = (pin_of(&sch, r1, "2"), pin_of(&sch, r2, "1"));
        let r = sch.add_by_pins(s, &[a, b], "", None, FAIL).unwrap();
        // Tip → escape, escape → escape, escape → tip: three wires on one line.
        assert_eq!(r.wires.len(), 3);
    }
}
