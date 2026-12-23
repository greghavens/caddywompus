//! Signals, contact references, airwires, routing, vias and copper pours (§12), and
//! the design-rule check that runs over them (`Board.runDrc`, §7).
//!
//! # Copper model
//!
//! A board's copper lives in [`Copper`]: its signals, the copper wires, vias and
//! pours each of them owns, the contacts (pads and SMDs of placed elements) bound to
//! a signal, and the packages the elements are drawn from. Everything is held by id.
//!
//! A contact's copper is its package pad or SMD carried through the element's
//! placement: rotated by the element angle about the package origin, then mirrored
//! in x when the element is on the bottom side, then moved to the element origin. A
//! through-hole pad has copper on every copper layer of the stack; an SMD on layer 1,
//! or on layer 16 when its element is mirrored.
//!
//! # Connectivity and airwires
//!
//! Two pieces of copper of one signal are connected when they share a copper layer
//! and one touches the other: a wire end, a via centre or a contact centre lies on
//! the other's copper, or a pour outline holds it. The connected groups of a signal
//! are joined by airwires along a minimum spanning tree: starting from the group of
//! the signal's first piece, the shortest gap from the tree to any other group is
//! added until every group is in the tree. A gap is measured between the anchor
//! points of the groups (contact and via centres, wire ends, pour vertices); ties
//! keep the earlier group and the earlier anchor.
//!
//! # Design-rule check
//!
//! [`Board::run_drc`] checks the copper against the board's design rules (absent
//! parameters take the shipped defaults: 6 mil clearances, 6 mil width, 0.35 mm
//! drill, 40 mil to the outline, 6 mil drill distance) and records each finding as an
//! [`Error`]:
//!
//! - `Copper Width`: a signal wire narrower than `msWidth` (or its net class width).
//! - `Drill Size`: a via or pad drill below `msDrill` (or its net class drill).
//! - `Overlap`: copper of two different signals touching on one layer.
//! - `Copper Clearance`: copper of two different signals on one layer closer than the
//!   clearance of their kinds (`mdWireWire` … `mdSmdSmd`), or the larger net class
//!   clearance of the two.
//! - `Board Outline Clearance`: copper closer to the outline than
//!   `mdCopperDimension` (0 turns the check off).
//! - `Drill Clearance`: two drills whose edges are closer than `mdDrill`.
//! - `Air Wire`: every unrouted connection, of the airwire error type.
//!
//! Errors are numbered in the order found and all of them are kept: the rules'
//! `maxErrors` parameter (999999 in a new rule set) is carried with the rules but
//! limits nothing. An error's signature is `type,layer,key` with the key a
//! 16-digit hexadecimal hash over the finding's marker polygons.

use crate::board::Board;
use crate::drcpoly::{RULE_TYPES, centre, circle, round_half_away, rule, signature};
use crate::enums::{
    BendStyles, ErrorStates, ErrorTypes, PolyPourConnectionStyles, PolyPourFillStyles,
    RouteConnect, ViaShapes, ViaSolderMasks,
};
use crate::error::EcadError;
use crate::ids::{ElementId, PolyPourId, SignalId, ViaId, WireId};
use crate::layers::Error;
use crate::library::Package;
use crate::stackup::{DIMENSION_LAYER, parse_length_mm};
use crate::units::{EcadPoint2D, coord_ok, mm2u, size_ok};

/// The Vias layer.
pub const VIAS_LAYER: usize = 18;
/// The Pads layer.
pub const PADS_LAYER: usize = 17;
/// Default width of a new pour's outline and fill (6 mil).
pub const DEFAULT_POUR_WIDTH: i32 = 48_768;
/// Default hatch spacing of a pour (50 mil).
pub const DEFAULT_POUR_SPACING: i32 = 406_400;

// ------------------------------------------------------------------- objects --

/// A board signal (§12.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Signal {
    pub(crate) id: SignalId,
    pub(crate) name: String,
    pub(crate) class: usize,
    pub(crate) air_wires_hidden: bool,
}

impl Signal {
    /// The signal's id.
    #[must_use]
    pub fn id(&self) -> SignalId {
        self.id
    }
    /// The name, as given.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    /// The net class number.
    #[must_use]
    pub fn net_class(&self) -> usize {
        self.class
    }
    /// Whether its airwires are hidden (display only).
    #[must_use]
    pub fn air_wires_hidden(&self) -> bool {
        self.air_wires_hidden
    }
}

/// A copper wire of a signal.
#[derive(Clone, Debug, PartialEq)]
pub struct CopperWire {
    pub(crate) id: WireId,
    pub(crate) signal: SignalId,
    pub(crate) layer: usize,
    pub(crate) start: EcadPoint2D,
    pub(crate) end: EcadPoint2D,
    pub(crate) width: i32,
    pub(crate) curve: f64,
    pub(crate) locked: bool,
    pub(crate) cap_styles: crate::outline::CapStyles,
}

impl CopperWire {
    /// End styles (round end and join, automatic caps for a new wire).
    #[must_use]
    pub fn cap_styles(&self) -> crate::outline::CapStyles {
        self.cap_styles
    }
    /// Sets the end styles.
    pub fn set_cap_styles(&mut self, styles: crate::outline::CapStyles) {
        self.cap_styles = styles;
    }
    /// The wire as its outline needs it (its curve in millionths of a degree).
    #[must_use]
    pub fn shape(&self) -> crate::outline::WireShape {
        crate::outline::WireShape {
            start: (self.start.x(), self.start.y()),
            end: (self.end.x(), self.end.y()),
            width: self.width,
            curve: crate::outline::round(self.curve * 1_000_000.0),
            styles: self.cap_styles,
        }
    }
    /// The wire's id.
    #[must_use]
    pub fn id(&self) -> WireId {
        self.id
    }
    /// Its signal.
    #[must_use]
    pub fn signal(&self) -> SignalId {
        self.signal
    }
    /// Copper layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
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
    /// Width.
    #[must_use]
    pub fn width(&self) -> i32 {
        self.width
    }
    /// Arc angle in degrees (0 = straight; positive = counterclockwise).
    #[must_use]
    pub fn curve(&self) -> f64 {
        self.curve
    }
    /// The wire's length: the chord for a straight wire, the arc for a curved one.
    #[must_use]
    pub fn length(&self) -> f64 {
        let chord = dist(pt(self.start), pt(self.end));
        if self.curve == 0.0 {
            return chord;
        }
        let a = self.curve.abs().to_radians();
        let r = chord / (2.0 * (a / 2.0).sin());
        r * a
    }
}

/// A via (§12.5).
#[derive(Clone, Debug, PartialEq)]
pub struct Via {
    pub(crate) id: ViaId,
    pub(crate) signal: SignalId,
    pub(crate) center: EcadPoint2D,
    pub(crate) drill: i32,
    pub(crate) diameter: i32,
    pub(crate) shape: ViaShapes,
    pub(crate) start_layer: usize,
    pub(crate) end_layer: usize,
    pub(crate) solder_mask: ViaSolderMasks,
    pub(crate) locked: bool,
}

impl Via {
    /// The via's id.
    #[must_use]
    pub fn id(&self) -> ViaId {
        self.id
    }
    /// Its signal.
    #[must_use]
    pub fn signal(&self) -> SignalId {
        self.signal
    }
    /// Centre.
    #[must_use]
    pub fn center(&self) -> EcadPoint2D {
        self.center
    }
    /// Drill diameter.
    #[must_use]
    pub fn drill(&self) -> i32 {
        self.drill
    }
    /// Stored copper diameter (0 = the minimum from the annular-ring rules).
    #[must_use]
    pub fn diameter(&self) -> i32 {
        self.diameter
    }
    /// Shape on the outer layers.
    #[must_use]
    pub fn shape(&self) -> ViaShapes {
        self.shape
    }
    /// Top layer of the span.
    #[must_use]
    pub fn start_layer(&self) -> usize {
        self.start_layer
    }
    /// Bottom layer of the span.
    #[must_use]
    pub fn end_layer(&self) -> usize {
        self.end_layer
    }
    /// Solder-mask setting.
    #[must_use]
    pub fn solder_mask(&self) -> ViaSolderMasks {
        self.solder_mask
    }
    /// Locked flag.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }
    /// Whether the via has copper on `layer`.
    #[must_use]
    pub fn spans(&self, layer: usize) -> bool {
        (self.start_layer..=self.end_layer).contains(&layer)
    }
}

/// The settings of a new via (§12.5 `ViaInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct ViaInput {
    /// Centre.
    pub center: EcadPoint2D,
    /// Drill, 1..64 000 000.
    pub drill: i32,
    /// Copper diameter, 0..64 000 000 (0 = from the rules).
    pub diameter: i32,
    /// Shape (default round).
    pub shape: ViaShapes,
    /// First layer of the span (0 together with `end_layer` 0 = through).
    pub start_layer: usize,
    /// Last layer of the span.
    pub end_layer: usize,
    /// Solder mask: auto or tented.
    pub solder_mask: ViaSolderMasks,
}

impl ViaInput {
    /// A through via with the defaults.
    #[must_use]
    pub fn new(center: EcadPoint2D, drill: i32) -> Self {
        Self {
            center,
            drill,
            diameter: 0,
            shape: ViaShapes::RoundViaShape,
            start_layer: 0,
            end_layer: 0,
            solder_mask: ViaSolderMasks::AutoViaSolderMask,
        }
    }
}

/// A copper pour (§12.6).
#[derive(Clone, Debug, PartialEq)]
pub struct PolyPour {
    pub(crate) id: PolyPourId,
    pub(crate) signal: SignalId,
    pub(crate) layer: usize,
    pub(crate) vertices: Vec<EcadPoint2D>,
    pub(crate) width: i32,
    pub(crate) isolate: i32,
    pub(crate) rank: i32,
    pub(crate) fill_style: PolyPourFillStyles,
    pub(crate) spacing: Option<i32>,
    pub(crate) connection_style: PolyPourConnectionStyles,
    pub(crate) thermal_width: i32,
    pub(crate) orphans: bool,
    pub(crate) fast_fill: bool,
    pub(crate) fill_visible: bool,
    pub(crate) locked: bool,
}

impl PolyPour {
    /// The pour's id.
    #[must_use]
    pub fn id(&self) -> PolyPourId {
        self.id
    }
    /// Its signal.
    #[must_use]
    pub fn signal(&self) -> SignalId {
        self.signal
    }
    /// Copper layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
    /// Outline vertices in input order.
    #[must_use]
    pub fn vertices(&self) -> &[EcadPoint2D] {
        &self.vertices
    }
    /// Outline edges: edge i runs from vertex i to i+1, the last closes the outline.
    #[must_use]
    pub fn edges(&self) -> Vec<(EcadPoint2D, EcadPoint2D)> {
        let n = self.vertices.len();
        (0..n)
            .map(|i| (self.vertices[i], self.vertices[(i + 1) % n]))
            .collect()
    }
    /// Fill line width.
    #[must_use]
    pub fn width(&self) -> i32 {
        self.width
    }
    /// Own isolation (the larger of this and the rules applies).
    #[must_use]
    pub fn isolate(&self) -> i32 {
        self.isolate
    }
    /// Rank, 1..6.
    #[must_use]
    pub fn rank(&self) -> i32 {
        self.rank
    }
    /// Fill style.
    #[must_use]
    pub fn fill_style(&self) -> PolyPourFillStyles {
        self.fill_style
    }
    /// Hatch spacing; a pour never hatched reports 406 400.
    #[must_use]
    pub fn spacing(&self) -> i32 {
        self.spacing.unwrap_or(DEFAULT_POUR_SPACING)
    }
    /// Connection style to contacts.
    #[must_use]
    pub fn connection_style(&self) -> PolyPourConnectionStyles {
        self.connection_style
    }
    /// Thermal spoke width.
    #[must_use]
    pub fn thermal_width(&self) -> i32 {
        self.thermal_width
    }
    /// Whether unconnected islands are kept.
    #[must_use]
    pub fn orphans(&self) -> bool {
        self.orphans
    }
    /// Fast fill flag.
    #[must_use]
    pub fn fast_fill(&self) -> bool {
        self.fast_fill
    }
    /// Whether the fill is shown (false = outline only).
    #[must_use]
    pub fn fill_visible(&self) -> bool {
        self.fill_visible
    }
    /// Locked flag.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }
}

/// The settings of a new pour (§12.6 `PolyPourInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct PolyPourInput {
    /// Outline vertices.
    pub vertices: Vec<EcadPoint2D>,
    /// Copper layer.
    pub layer: usize,
    /// Fill width (default 6 mil).
    pub width: i32,
    /// Own isolation (default 0).
    pub isolate: i32,
    /// Rank 1..6 (default 1).
    pub rank: i32,
    /// Fill style (default solid).
    pub fill_style: PolyPourFillStyles,
    /// Hatch spacing (default 50 mil).
    pub spacing: i32,
    /// Connection style (default thermal).
    pub connection_style: PolyPourConnectionStyles,
    /// Thermal width (default 6 mil).
    pub thermal_width: i32,
    /// Keep islands (default false).
    pub orphans: bool,
    /// Fast fill (default false).
    pub fast_fill: bool,
}

impl PolyPourInput {
    /// The input with every default.
    #[must_use]
    pub fn new(vertices: Vec<EcadPoint2D>, layer: usize) -> Self {
        Self {
            vertices,
            layer,
            width: DEFAULT_POUR_WIDTH,
            isolate: 0,
            rank: 1,
            fill_style: PolyPourFillStyles::SolidPolyPourFillStyle,
            spacing: DEFAULT_POUR_SPACING,
            connection_style: PolyPourConnectionStyles::ThermalPolyPourConnectionStyle,
            thermal_width: DEFAULT_POUR_WIDTH,
            orphans: false,
            fast_fill: false,
        }
    }
}

/// A contact of a placed element bound to a signal (§12.2).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ContactRef {
    pub(crate) signal: SignalId,
    pub(crate) element: ElementId,
    pub(crate) contact: String,
    pub(crate) route: RouteConnect,
    pub(crate) routetag: String,
}

impl ContactRef {
    /// Its signal.
    #[must_use]
    pub fn signal(&self) -> SignalId {
        self.signal
    }
    /// The element.
    #[must_use]
    pub fn element(&self) -> ElementId {
        self.element
    }
    /// The contact (pad or SMD) name within the package.
    #[must_use]
    pub fn contact(&self) -> &str {
        &self.contact
    }
    /// All or any of the contacts of a gate pin must be routed.
    #[must_use]
    pub fn route(&self) -> RouteConnect {
        self.route
    }
    /// `gate.pin` for any-routed contacts, else empty.
    #[must_use]
    pub fn routetag(&self) -> &str {
        &self.routetag
    }
}

/// One unrouted connection (§12.3).
#[derive(Clone, Debug, PartialEq)]
pub struct AirWire {
    /// Its signal.
    pub signal: SignalId,
    /// Start point.
    pub start: EcadPoint2D,
    /// End point.
    pub end: EcadPoint2D,
    /// Layers the start connects on.
    pub start_layers: Vec<usize>,
    /// Layers the end connects on.
    pub end_layers: Vec<usize>,
    /// The contact at the start (`None` on a via, wire or pour).
    pub start_contact: Option<(ElementId, String)>,
    /// The contact at the end.
    pub end_contact: Option<(ElementId, String)>,
}

impl AirWire {
    /// Straight length between the ends (0 for pieces at one point on different
    /// layers).
    #[must_use]
    pub fn length(&self) -> f64 {
        dist(pt(self.start), pt(self.end))
    }
    /// Whether the start connects on `layer`.
    #[must_use]
    pub fn start_connects_on_layer(&self, layer: usize) -> bool {
        self.start_layers.contains(&layer)
    }
    /// Whether the end connects on `layer`.
    #[must_use]
    pub fn end_connects_on_layer(&self, layer: usize) -> bool {
        self.end_layers.contains(&layer)
    }
}

/// The result of a routing call (§12.4 `SignalRouteResult`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SignalRouteResult {
    /// New wires in path order.
    pub wires: Vec<WireId>,
    /// New vias in path order.
    pub vias: Vec<ViaId>,
    /// Both pieces of every wire the route split.
    pub split_wires: Vec<WireId>,
    /// Airwires skipped because earlier routes of the call removed them.
    pub skipped_air_wire_count: usize,
    /// Airwires of the signal after the change.
    pub air_wire_count: usize,
}

/// One step of a [`RouteInput`].
#[derive(Clone, Debug, PartialEq)]
enum RouteStep {
    Line {
        to: EcadPoint2D,
        width: i32,
    },
    Arc {
        to: EcadPoint2D,
        curve: f64,
        width: i32,
    },
    ChangeLayer {
        layer: usize,
        drill: i32,
        diameter: i32,
    },
}

/// A route under construction (§12.4 `RouteInput`); every step returns the input and
/// a failing step leaves it unchanged.
#[derive(Clone, Debug, PartialEq)]
pub struct RouteInput {
    signal: SignalId,
    start_point: EcadPoint2D,
    start_layer: usize,
    /// Default width of later steps (0 = the net class width).
    pub width: i32,
    current_point: EcadPoint2D,
    current_layer: usize,
    steps: Vec<RouteStep>,
}

impl RouteInput {
    /// Where the route starts.
    #[must_use]
    pub fn start_point(&self) -> EcadPoint2D {
        self.start_point
    }
    /// The layer it starts on.
    #[must_use]
    pub fn start_layer(&self) -> usize {
        self.start_layer
    }
    /// The end of the last step.
    #[must_use]
    pub fn current_point(&self) -> EcadPoint2D {
        self.current_point
    }
    /// The layer of the last step.
    #[must_use]
    pub fn current_layer(&self) -> usize {
        self.current_layer
    }

    /// Adds straight wires to `to`, bent per `bend`.
    pub fn line_to(
        &mut self,
        to: EcadPoint2D,
        bend: BendStyles,
        width: i32,
    ) -> Result<&mut Self, EcadError> {
        check_point(to)?;
        if to == self.current_point {
            return Err(EcadError::caller("the point equals the current point"));
        }
        if !size_ok(width) {
            return Err(EcadError::caller(format!(
                "the width {width} is outside 0..64000000"
            )));
        }
        let w = if width == 0 { self.width } else { width };
        for p in bend_points(self.current_point, to, bend)
            .into_iter()
            .skip(1)
        {
            self.steps.push(RouteStep::Line { to: p, width: w });
        }
        self.current_point = to;
        Ok(self)
    }

    /// Adds an arc to `to`; `curve` ≠ 0, |curve| < 360, positive = counterclockwise.
    pub fn arc_to(
        &mut self,
        to: EcadPoint2D,
        curve: f64,
        width: i32,
    ) -> Result<&mut Self, EcadError> {
        check_point(to)?;
        if curve == 0.0 || curve.abs() >= 360.0 {
            return Err(EcadError::caller(format!(
                "the curve {curve} must be non-zero and within ±360"
            )));
        }
        if to == self.current_point {
            return Err(EcadError::caller("the point equals the current point"));
        }
        if !size_ok(width) {
            return Err(EcadError::caller(format!(
                "the width {width} is outside 0..64000000"
            )));
        }
        let w = if width == 0 { self.width } else { width };
        self.steps.push(RouteStep::Arc {
            to,
            curve,
            width: w,
        });
        self.current_point = to;
        Ok(self)
    }

    /// Switches to `layer` with a via at the current point.
    pub fn change_layer(
        &mut self,
        layer: usize,
        drill: i32,
        diameter: i32,
    ) -> Result<&mut Self, EcadError> {
        if !(1..=16).contains(&layer) {
            return Err(EcadError::caller(format!(
                "layer {layer} is not a copper layer"
            )));
        }
        if !size_ok(drill) || !size_ok(diameter) {
            return Err(EcadError::caller(
                "the drill and diameter must be within 0..64000000",
            ));
        }
        self.steps.push(RouteStep::ChangeLayer {
            layer,
            drill,
            diameter,
        });
        self.current_layer = layer;
        Ok(self)
    }
}

/// The board's copper.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Copper {
    pub(crate) signals: Vec<Signal>,
    pub(crate) wires: Vec<CopperWire>,
    pub(crate) vias: Vec<Via>,
    pub(crate) pours: Vec<PolyPour>,
    pub(crate) contacts: Vec<ContactRef>,
    pub(crate) packages: Vec<Package>,
}

impl Copper {
    /// The signals in creation order.
    #[must_use]
    pub fn signals(&self) -> &[Signal] {
        &self.signals
    }
    /// A signal by id.
    #[must_use]
    pub fn signal(&self, id: SignalId) -> Option<&Signal> {
        self.signals.iter().find(|s| s.id == id)
    }
    /// A signal by exact name.
    #[must_use]
    pub fn signal_by_name(&self, name: &str) -> Option<&Signal> {
        self.signals.iter().find(|s| s.name == name)
    }
    /// Every copper wire.
    #[must_use]
    pub fn wires(&self) -> &[CopperWire] {
        &self.wires
    }
    /// The copper wires of one signal.
    #[must_use]
    pub fn signal_wires(&self, s: SignalId) -> Vec<&CopperWire> {
        self.wires.iter().filter(|w| w.signal == s).collect()
    }
    /// Every via of every signal.
    #[must_use]
    pub fn vias(&self) -> &[Via] {
        &self.vias
    }
    /// The vias of one signal.
    #[must_use]
    pub fn signal_vias(&self, s: SignalId) -> Vec<&Via> {
        self.vias.iter().filter(|v| v.signal == s).collect()
    }
    /// Every pour.
    #[must_use]
    pub fn pours(&self) -> &[PolyPour] {
        &self.pours
    }
    /// The pours of one signal.
    #[must_use]
    pub fn signal_pours(&self, s: SignalId) -> Vec<&PolyPour> {
        self.pours.iter().filter(|p| p.signal == s).collect()
    }
    /// The contacts bound to one signal.
    #[must_use]
    pub fn contact_refs(&self, s: SignalId) -> Vec<&ContactRef> {
        self.contacts.iter().filter(|c| c.signal == s).collect()
    }
    /// The board's packages.
    #[must_use]
    pub fn packages(&self) -> &[Package] {
        &self.packages
    }
}

// ------------------------------------------------------------------ geometry --

type P = (f64, f64);

fn pt(p: EcadPoint2D) -> P {
    (f64::from(p.x()), f64::from(p.y()))
}

fn dist(a: P, b: P) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// Distance from `p` to the segment a–b.
fn point_seg(p: P, a: P, b: P) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    if len2 == 0.0 {
        return dist(p, a);
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0);
    dist(p, (a.0 + t * dx, a.1 + t * dy))
}

fn cross(o: P, a: P, b: P) -> f64 {
    (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
}

fn segs_cross(a: P, b: P, c: P, d: P) -> bool {
    let d1 = cross(c, d, a);
    let d2 = cross(c, d, b);
    let d3 = cross(a, b, c);
    let d4 = cross(a, b, d);
    ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
}

/// Distance between the segments a–b and c–d (0 when they cross).
fn seg_seg(a: P, b: P, c: P, d: P) -> f64 {
    if segs_cross(a, b, c, d) {
        return 0.0;
    }
    point_seg(a, c, d)
        .min(point_seg(b, c, d))
        .min(point_seg(c, a, b))
        .min(point_seg(d, a, b))
}

fn inside_polygon(p: P, poly: &[P]) -> bool {
    let mut inside = false;
    let n = poly.len();
    let mut j = n.wrapping_sub(1);
    for i in 0..n {
        let (a, b) = (poly[i], poly[j]);
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) + a.0 {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// A copper outline: a thick segment (wire, round pad or via) or a polygon.
#[derive(Clone, Debug, PartialEq)]
enum Shape {
    Capsule { a: P, b: P, r: f64 },
    Polygon(Vec<P>),
}

impl Shape {
    fn edges(&self) -> Vec<(P, P)> {
        match self {
            Shape::Capsule { a, b, .. } => vec![(*a, *b)],
            Shape::Polygon(v) => (0..v.len()).map(|i| (v[i], v[(i + 1) % v.len()])).collect(),
        }
    }

    fn radius(&self) -> f64 {
        match self {
            Shape::Capsule { r, .. } => *r,
            Shape::Polygon(_) => 0.0,
        }
    }

    fn contains(&self, p: P) -> bool {
        match self {
            Shape::Capsule { a, b, r } => point_seg(p, *a, *b) <= *r,
            Shape::Polygon(v) => {
                inside_polygon(p, v)
                    || v.iter()
                        .zip(v.iter().cycle().skip(1))
                        .any(|(a, b)| point_seg(p, *a, *b) == 0.0)
            }
        }
    }

    fn any_point(&self) -> P {
        match self {
            Shape::Capsule { a, .. } => *a,
            Shape::Polygon(v) => v[0],
        }
    }

    /// Gap between two outlines (negative or zero when they touch or overlap).
    fn gap(&self, other: &Shape) -> f64 {
        if self.contains(other.any_point()) || other.contains(self.any_point()) {
            return -1.0;
        }
        let mut best = f64::INFINITY;
        for (a, b) in self.edges() {
            for (c, d) in other.edges() {
                best = best.min(seg_seg(a, b, c, d));
            }
        }
        best - self.radius() - other.radius()
    }
}

/// A rectangle of `w` × `h` centred on `c`, turned by `angle` degrees.
fn rect(c: P, w: f64, h: f64, angle: f64) -> Vec<P> {
    let (s, co) = angle.to_radians().sin_cos();
    [
        (-w / 2.0, -h / 2.0),
        (w / 2.0, -h / 2.0),
        (w / 2.0, h / 2.0),
        (-w / 2.0, h / 2.0),
    ]
    .iter()
    .map(|&(x, y)| (c.0 + x * co - y * s, c.1 + x * s + y * co))
    .collect()
}

/// A regular octagon of width `d` centred on `c`.
fn octagon(c: P, d: f64, angle: f64) -> Vec<P> {
    let r = d / 2.0 / (std::f64::consts::PI / 8.0).cos();
    (0..8)
        .map(|i| {
            let a = (angle + 22.5 + 45.0 * f64::from(i)).to_radians();
            (c.0 + r * a.cos(), c.1 + r * a.sin())
        })
        .collect()
}

/// Rotates `p` by `angle` degrees, then mirrors x when `mirror`, then moves it by `o`.
fn place(p: P, angle: f64, mirror: bool, o: P) -> P {
    let (s, c) = angle.to_radians().sin_cos();
    let (mut x, y) = (p.0 * c - p.1 * s, p.0 * s + p.1 * c);
    if mirror {
        x = -x;
    }
    (o.0 + x, o.1 + y)
}

fn round_point(p: P) -> EcadPoint2D {
    // Board coordinates stay within ±640 000 000, well inside i32.
    #[allow(clippy::cast_possible_truncation)]
    EcadPoint2D::create(p.0.round() as i32, p.1.round() as i32)
}

fn check_point(p: EcadPoint2D) -> Result<(), EcadError> {
    if coord_ok(p.x()) && coord_ok(p.y()) {
        Ok(())
    } else {
        Err(EcadError::caller("a point is outside the ±640000000 range"))
    }
}

/// The corner points of a bent connection from `a` to `b` (both ends included).
fn bend_points(a: EcadPoint2D, b: EcadPoint2D, bend: BendStyles) -> Vec<EcadPoint2D> {
    let (dx, dy) = (b.x() - a.x(), b.y() - a.y());
    if dx == 0 || dy == 0 || dx.abs() == dy.abs() {
        return vec![a, b];
    }
    let corner = match bend {
        BendStyles::StraightBendStyle => return vec![a, b],
        BendStyles::HorizontalThenVerticalBendStyle => EcadPoint2D::create(b.x(), a.y()),
        BendStyles::VerticalThenHorizontalBendStyle => EcadPoint2D::create(a.x(), b.y()),
        BendStyles::StraightThenDiagonalBendStyle => {
            let run = dx.abs().max(dy.abs()) - dx.abs().min(dy.abs());
            if dx.abs() > dy.abs() {
                EcadPoint2D::create(a.x() + run * dx.signum(), a.y())
            } else {
                EcadPoint2D::create(a.x(), a.y() + run * dy.signum())
            }
        }
        BendStyles::DiagonalThenStraightBendStyle => {
            let m = dx.abs().min(dy.abs());
            EcadPoint2D::create(a.x() + m * dx.signum(), a.y() + m * dy.signum())
        }
    };
    vec![a, corner, b]
}

// ------------------------------------------------------------- rule values --

/// A rule parameter as internal units, with the shipped default when absent.
fn rule_len(board: &Board, name: &str, default_mm: f64) -> i32 {
    board
        .design_rules
        .get(name)
        .and_then(|v| parse_length_mm(v).ok())
        .map_or_else(|| mm2u(default_mm), mm2u)
}

fn rule_num(board: &Board, name: &str, default: f64) -> f64 {
    board
        .design_rules
        .get(name)
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(default)
}

const MIL: f64 = 0.0254;

/// The copper diameter of a drill from a restring family: drill + 2·ring, the ring
/// being `rv` of the drill clamped to `[rlMin, rlMax]`.
fn restring_diameter(board: &Board, suffix: &str, drill: i32, min_mil: f64) -> i32 {
    let frac = rule_num(board, &format!("rv{suffix}"), 0.25);
    let min = f64::from(rule_len(board, &format!("rlMin{suffix}"), min_mil * MIL));
    let max = f64::from(rule_len(board, &format!("rlMax{suffix}"), 20.0 * MIL));
    let ring = (f64::from(drill) * frac).max(min).min(max);
    // A drill plus two rings stays within the size range.
    #[allow(clippy::cast_possible_truncation)]
    let d = (f64::from(drill) + 2.0 * ring).round() as i32;
    d
}

// ----------------------------------------------------------- copper pieces --

/// What a piece of copper is, for clearance kinds and airwire ends.
#[derive(Clone, Debug, PartialEq)]
enum PieceKind {
    Wire(WireId),
    Via(ViaId),
    Pad(ElementId, String),
    Smd(ElementId, String),
    Pour(PolyPourId),
}

#[derive(Clone, Debug)]
struct Piece {
    kind: PieceKind,
    signal: Option<SignalId>,
    layers: Vec<usize>,
    shape: Shape,
    anchors: Vec<P>,
    drill: Option<(P, i32)>,
}

impl Board {
    /// The board's copper.
    #[must_use]
    pub fn copper(&self) -> &Copper {
        &self.copper
    }

    /// The copper layers of the stack, top to bottom (1 and 16 without a layer
    /// setup).
    #[must_use]
    pub fn copper_layers(&self) -> Vec<usize> {
        let l = self.design_rules.copper_layers();
        if l.is_empty() { vec![1, 16] } else { l }
    }

    /// Adds a package to the board library (elements name their package).
    pub fn add_package(&mut self, package: Package) {
        match self
            .copper
            .packages
            .iter_mut()
            .find(|p| p.name() == package.name())
        {
            Some(slot) => *slot = package,
            None => self.copper.packages.push(package),
        }
    }

    fn element_package(&self, e: ElementId) -> Option<(&crate::board::Element, &Package)> {
        let el = self.element(e)?;
        let pkg = self
            .copper
            .packages
            .iter()
            .find(|p| p.name() == el.package())?;
        Some((el, pkg))
    }

    /// The board position of a contact (`center` of §12.2).
    #[must_use]
    pub fn contact_center(&self, element: ElementId, contact: &str) -> Option<EcadPoint2D> {
        self.contact_piece(element, contact, None)
            .map(|p| round_point(p.anchors[0]))
    }

    /// Whether a contact connects on `layer`: a through-hole pad on every copper layer
    /// of the stack, an SMD on the outer layer it lands on after mirroring.
    #[must_use]
    pub fn contact_connects_on_layer(
        &self,
        element: ElementId,
        contact: &str,
        layer: usize,
    ) -> bool {
        self.contact_piece(element, contact, None)
            .is_some_and(|p| p.layers.contains(&layer))
    }

    /// The scope facts of an element's pad or SMD, placed: its kind, layers (a
    /// pad spans every layer it reaches), signal, element, and the bounds of its
    /// copper shape. `None` when the element or contact does not exist.
    #[must_use]
    pub fn contact_scope_facts(
        &self,
        element: ElementId,
        contact: &str,
    ) -> Option<crate::scope::ScopeObject> {
        use crate::scope::{ObjectKind, ScopeObject};
        let (el, pkg) = self.element_package(element)?;
        let is_pad = pkg.pad(contact).is_some();
        let piece = self.contact_piece(element, contact, None)?;
        let pts: Vec<P> = match &piece.shape {
            Shape::Capsule { a, b, r } => vec![
                (a.0.min(b.0) - r, a.1.min(b.1) - r),
                (a.0.max(b.0) + r, a.1.max(b.1) + r),
            ],
            Shape::Polygon(v) => v.clone(),
        };
        #[allow(clippy::cast_possible_truncation)]
        let bounds = pts
            .iter()
            .fold(None, |acc: Option<(i32, i32, i32, i32)>, q| {
                let (x, y) = (round_half_away(q.0), round_half_away(q.1));
                Some(acc.map_or((x, y, x, y), |b| {
                    (b.0.min(x), b.1.min(y), b.2.max(x), b.3.max(y))
                }))
            })?;
        let layers: Vec<u16> = piece
            .layers
            .iter()
            .map(|&l| u16::try_from(l).unwrap_or(u16::MAX))
            .collect();
        let signal = self
            .copper
            .contacts
            .iter()
            .find(|c| c.element() == element && c.contact() == contact)
            .and_then(|c| self.copper.signal(c.signal()))
            .map(|s| {
                (
                    s.name().to_owned(),
                    i32::try_from(s.net_class()).unwrap_or(i32::MAX),
                )
            });
        Some(ScopeObject {
            kind: if is_pad {
                ObjectKind::Pad
            } else {
                ObjectKind::Smd
            },
            object_type: if is_pad { 29 } else { 48 },
            layer: if is_pad {
                None
            } else {
                layers.first().copied()
            },
            on_layers: layers.clone(),
            span: if is_pad { Some(layers) } else { None },
            signal,
            element: Some(el.name().to_owned()),
            element_attribute: None,
            via: None,
            ringless_layers: Vec::new(),
            bounds,
        })
    }

    fn contact_piece(
        &self,
        element: ElementId,
        contact: &str,
        signal: Option<SignalId>,
    ) -> Option<Piece> {
        let (el, pkg) = self.element_package(element)?;
        let o = (f64::from(el.x()), f64::from(el.y()));
        let (ang, mir) = (el.angle(), el.mirror());
        if let Some(pad) = pkg.pad(contact) {
            let c = place(pt(pad.center()), ang, mir, o);
            let d = if pad.diameter() > 0 {
                pad.diameter()
            } else {
                restring_diameter(self, "PadTop", pad.drill(), 10.0)
            };
            let df = f64::from(d);
            let a = pad.angle() + ang;
            let shape = match pad.shape() {
                crate::enums::PadShapes::SquarePadShape => Shape::Polygon(rect(c, df, df, a)),
                crate::enums::PadShapes::OctagonPadShape => Shape::Polygon(octagon(c, df, a)),
                _ => Shape::Capsule {
                    a: c,
                    b: c,
                    r: df / 2.0,
                },
            };
            return Some(Piece {
                kind: PieceKind::Pad(element, contact.to_owned()),
                signal,
                layers: self.copper_layers(),
                shape,
                anchors: vec![c],
                drill: Some((c, pad.drill())),
            });
        }
        let smd = pkg.smd(contact)?;
        let c = place(pt(smd.center()), ang, mir, o);
        let a = if mir {
            -(smd.angle() + ang)
        } else {
            smd.angle() + ang
        };
        let layer = if (smd.layer() == 1) != mir { 1 } else { 16 };
        Some(Piece {
            kind: PieceKind::Smd(element, contact.to_owned()),
            signal,
            layers: vec![layer],
            shape: Shape::Polygon(rect(c, f64::from(smd.width()), f64::from(smd.height()), a)),
            anchors: vec![c],
            drill: None,
        })
    }

    fn via_diameter(&self, v: &Via) -> i32 {
        let min = restring_diameter(self, "ViaOuter", v.drill, 8.0);
        v.diameter.max(min)
    }

    /// Every piece of copper on the board, signal by signal (contacts of elements
    /// without a signal last).
    fn pieces(&self) -> Vec<Piece> {
        let mut out = Vec::new();
        for w in &self.copper.wires {
            let (a, b) = (pt(w.start), pt(w.end));
            out.push(Piece {
                kind: PieceKind::Wire(w.id),
                signal: Some(w.signal),
                layers: vec![w.layer],
                shape: Shape::Capsule {
                    a,
                    b,
                    r: f64::from(w.width) / 2.0,
                },
                anchors: vec![a, b],
                drill: None,
            });
        }
        for v in &self.copper.vias {
            let c = pt(v.center);
            let d = f64::from(self.via_diameter(v));
            let shape = match v.shape {
                ViaShapes::SquareViaShape => Shape::Polygon(rect(c, d, d, 0.0)),
                ViaShapes::OctagonViaShape => Shape::Polygon(octagon(c, d, 0.0)),
                ViaShapes::RoundViaShape => Shape::Capsule {
                    a: c,
                    b: c,
                    r: d / 2.0,
                },
            };
            out.push(Piece {
                kind: PieceKind::Via(v.id),
                signal: Some(v.signal),
                layers: self
                    .copper_layers()
                    .into_iter()
                    .filter(|l| v.spans(*l))
                    .collect(),
                shape,
                anchors: vec![c],
                drill: Some((c, v.drill)),
            });
        }
        for p in &self.copper.pours {
            let v: Vec<P> = p.vertices.iter().map(|q| pt(*q)).collect();
            out.push(Piece {
                kind: PieceKind::Pour(p.id),
                signal: Some(p.signal),
                layers: vec![p.layer],
                shape: Shape::Polygon(v.clone()),
                anchors: v,
                drill: None,
            });
        }
        for c in &self.copper.contacts {
            if let Some(p) = self.contact_piece(c.element, &c.contact, Some(c.signal)) {
                out.push(p);
            }
        }
        for el in self.elements() {
            if let Some(pkg) = self
                .copper
                .packages
                .iter()
                .find(|p| p.name() == el.package())
            {
                for name in pkg.contact_names() {
                    let bound = self
                        .copper
                        .contacts
                        .iter()
                        .any(|c| c.element == el.id() && c.contact == name);
                    if !bound && let Some(p) = self.contact_piece(el.id(), name, None) {
                        out.push(p);
                    }
                }
            }
        }
        out
    }

    // -------------------------------------------------------------- signals --

    fn signal_index(&self, s: SignalId) -> Result<usize, EcadError> {
        self.copper
            .signals
            .iter()
            .position(|x| x.id == s)
            .ok_or_else(|| EcadError::caller("the signal does not exist on this board"))
    }

    fn check_signal_name(&self, name: &str, except: Option<SignalId>) -> Result<(), EcadError> {
        if name.is_empty() {
            return Err(EcadError::caller("the signal name must not be empty"));
        }
        if name.contains(' ') || name.contains(';') {
            return Err(EcadError::caller(format!(
                "the signal name {name:?} must not contain a space or ';'"
            )));
        }
        if self
            .copper
            .signals
            .iter()
            .any(|s| s.name == name && Some(s.id) != except)
        {
            return Err(EcadError::caller(format!(
                "a signal named {name:?} already exists"
            )));
        }
        Ok(())
    }

    /// `Signals.add`: a new empty signal; only on a board without a linked
    /// schematic. The name is stored as given and must be unique (case-sensitive).
    pub fn add_signal(
        &mut self,
        name: &str,
        net_class: Option<usize>,
    ) -> Result<SignalId, EcadError> {
        if self.linked {
            return Err(EcadError::caller(
                "signals of a linked board follow the schematic nets",
            ));
        }
        self.check_signal_name(name, None)?;
        let class = net_class.unwrap_or(0);
        if self.classes.item_by_number(class).is_none() {
            return Err(EcadError::caller(format!("there is no net class {class}")));
        }
        let id = SignalId::fresh();
        self.copper.signals.push(Signal {
            id,
            name: name.to_owned(),
            class,
            air_wires_hidden: false,
        });
        Ok(id)
    }

    /// Adds the signal of a schematic net on a linked board (forward annotation).
    pub(crate) fn add_linked_signal(&mut self, name: &str, class: usize) -> SignalId {
        if let Some(s) = self.copper.signal_by_name(name) {
            return s.id;
        }
        let id = SignalId::fresh();
        self.copper.signals.push(Signal {
            id,
            name: name.to_owned(),
            class,
            air_wires_hidden: false,
        });
        id
    }

    /// `Signal.name` setter: renames never merge. On a linked board `:` is refused
    /// too.
    pub fn set_signal_name(&mut self, s: SignalId, name: &str) -> Result<(), EcadError> {
        let i = self.signal_index(s)?;
        self.check_signal_name(name, Some(s))?;
        if self.linked && name.contains(':') {
            return Err(EcadError::caller(format!(
                "the signal name {name:?} must not contain ':'"
            )));
        }
        self.copper.signals[i].name = name.to_owned();
        Ok(())
    }

    /// `Signal.netClass` setter.
    pub fn set_signal_class(&mut self, s: SignalId, class: usize) -> Result<(), EcadError> {
        let i = self.signal_index(s)?;
        if self.classes.item_by_number(class).is_none() {
            return Err(EcadError::caller(format!("there is no net class {class}")));
        }
        self.copper.signals[i].class = class;
        Ok(())
    }

    /// `Signal.airWiresHidden` setter.
    pub fn set_signal_air_wires_hidden(
        &mut self,
        s: SignalId,
        hidden: bool,
    ) -> Result<(), EcadError> {
        let i = self.signal_index(s)?;
        self.copper.signals[i].air_wires_hidden = hidden;
        Ok(())
    }

    /// Binds a contact of a placed element to a signal (the `SIGNAL` command; on a
    /// linked board the schematic does this). A contact belongs to one signal.
    pub fn connect_contact(
        &mut self,
        s: SignalId,
        element: ElementId,
        contact: &str,
    ) -> Result<(), EcadError> {
        self.signal_index(s)?;
        let (_, pkg) = self
            .element_package(element)
            .ok_or_else(|| EcadError::caller("the element or its package is not on this board"))?;
        if !pkg.has_contact(contact) {
            return Err(EcadError::caller(format!(
                "the package has no contact {contact:?}"
            )));
        }
        if self
            .copper
            .contacts
            .iter()
            .any(|c| c.element == element && c.contact == contact)
        {
            return Err(EcadError::caller(format!(
                "contact {contact:?} already belongs to a signal"
            )));
        }
        self.copper.contacts.push(ContactRef {
            signal: s,
            element,
            contact: contact.to_owned(),
            route: RouteConnect::AllRouteConnect,
            routetag: String::new(),
        });
        Ok(())
    }

    /// `Board.contactRefByName("element.contact")`: exact match including case.
    #[must_use]
    pub fn contact_ref_by_name(&self, name: &str) -> Option<&ContactRef> {
        let (el, ct) = name.split_once('.')?;
        let e = self.elements().iter().find(|e| e.name() == el)?;
        self.copper
            .contacts
            .iter()
            .find(|c| c.element == e.id() && c.contact == ct)
    }

    /// `Signal.deleteMe`: removes the signal's wires, vias and pours; its contacts
    /// stay, unconnected. Refused on a linked board while it connects contacts, and
    /// while any of its copper is locked or on a locked layer.
    pub fn delete_signal(&mut self, s: SignalId) -> Result<(), EcadError> {
        self.signal_index(s)?;
        if self.linked && self.copper.contacts.iter().any(|c| c.signal == s) {
            return Err(EcadError::caller(
                "the signal connects contacts of the linked schematic",
            ));
        }
        let locked = self
            .copper
            .wires
            .iter()
            .any(|w| w.signal == s && (w.locked || self.layers.is_locked(w.layer)))
            || self
                .copper
                .vias
                .iter()
                .any(|v| v.signal == s && (v.locked || self.layers.is_locked(VIAS_LAYER)))
            || self
                .copper
                .pours
                .iter()
                .any(|p| p.signal == s && (p.locked || self.layers.is_locked(p.layer)));
        if locked {
            return Err(EcadError::caller(
                "copper of the signal is locked or on a locked layer",
            ));
        }
        self.copper.wires.retain(|w| w.signal != s);
        self.copper.vias.retain(|v| v.signal != s);
        self.copper.pours.retain(|p| p.signal != s);
        self.copper.contacts.retain(|c| c.signal != s);
        self.copper.signals.retain(|x| x.id != s);
        Ok(())
    }

    /// `Signal.totalLength`: copper wire length plus, for every via, the board
    /// thickness between the layers it joins (copper and dielectric of the stack).
    pub fn signal_total_length(&self, s: SignalId) -> Result<f64, EcadError> {
        self.signal_index(s)?;
        let mut total: f64 = self
            .copper
            .wires
            .iter()
            .filter(|w| w.signal == s)
            .map(CopperWire::length)
            .sum();
        let stack = self.design_rules.copper_stack()?;
        for v in self.copper.vias.iter().filter(|v| v.signal == s) {
            let mut mm = 0.0;
            let mut started = false;
            for c in &stack {
                if c.number == v.start_layer {
                    started = true;
                    continue;
                }
                if started {
                    mm += c.dielectric_above + c.copper_thickness;
                }
                if c.number == v.end_layer {
                    break;
                }
            }
            total += f64::from(mm2u(mm));
        }
        Ok(total)
    }

    // ------------------------------------------------------------ airwires --

    /// The unrouted connections of a signal (§12.3).
    #[must_use]
    pub fn signal_air_wires(&self, s: SignalId) -> Vec<AirWire> {
        let pieces: Vec<Piece> = self
            .pieces()
            .into_iter()
            .filter(|p| p.signal == Some(s))
            .collect();
        air_wires(s, &pieces)
    }

    /// Every unrouted connection of every signal (`Board.airWires`).
    #[must_use]
    pub fn air_wires(&self) -> Vec<AirWire> {
        let all = self.pieces();
        self.copper
            .signals
            .iter()
            .flat_map(|s| {
                let mine: Vec<Piece> = all
                    .iter()
                    .filter(|p| p.signal == Some(s.id))
                    .cloned()
                    .collect();
                air_wires(s.id, &mine)
            })
            .collect()
    }

    // --------------------------------------------------------------- routing --

    fn check_route_layer(&self, layer: usize) -> Result<(), EcadError> {
        if !self.copper_layers().contains(&layer) {
            return Err(EcadError::caller(format!(
                "layer {layer} is not a signal layer of the stack"
            )));
        }
        if self.layers.is_locked(layer) {
            return Err(EcadError::caller(format!("layer {layer} is locked")));
        }
        Ok(())
    }

    fn route_width(&self, s: SignalId, width: i32) -> Result<i32, EcadError> {
        if !(0..=64_000_000).contains(&width) {
            return Err(EcadError::caller(format!(
                "the width {width} is outside 0..64000000"
            )));
        }
        if width > 0 {
            return Ok(width);
        }
        let class = self.copper.signals[self.signal_index(s)?].class;
        let w = self
            .classes
            .item_by_number(class)
            .map_or(0, crate::layers::Class::width);
        if w == 0 {
            return Err(EcadError::caller(
                "the width is 0 and the net class has no width",
            ));
        }
        Ok(w)
    }

    /// Checks one end of a route on `layer` against the rules of §12.4.
    fn check_route_end(
        &self,
        s: SignalId,
        p: EcadPoint2D,
        layer: usize,
        pieces: &[Piece],
    ) -> Result<(), EcadError> {
        let q = pt(p);
        for piece in pieces {
            match &piece.kind {
                PieceKind::Pad(..) | PieceKind::Smd(..) | PieceKind::Via(_)
                    if piece.anchors[0] == q =>
                {
                    match piece.signal {
                        None => {
                            return Err(EcadError::caller(
                                "a route end is on a contact of no signal",
                            ));
                        }
                        Some(o) if o != s => {
                            return Err(EcadError::caller(
                                "a route end is on the centre of another signal's contact or via",
                            ));
                        }
                        Some(_) if !piece.layers.contains(&layer) => {
                            return Err(EcadError::caller(format!(
                                "a route end is on a contact of the signal that is not on layer {layer}"
                            )));
                        }
                        Some(_) => {}
                    }
                }
                PieceKind::Wire(_) if piece.signal != Some(s) && piece.layers.contains(&layer) => {
                    if let Shape::Capsule { a, b, .. } = piece.shape
                        && point_seg(q, a, b) == 0.0
                    {
                        return Err(EcadError::caller(
                            "a route end is on the centre line of another signal's wire",
                        ));
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// Splits a same-signal wire on `layer` whose body (not an end) holds `p`.
    fn split_at(&mut self, s: SignalId, p: EcadPoint2D, layer: usize, out: &mut Vec<WireId>) {
        let q = pt(p);
        let Some(i) = self.copper.wires.iter().position(|w| {
            w.signal == s
                && w.layer == layer
                && w.curve == 0.0
                && w.start != p
                && w.end != p
                && point_seg(q, pt(w.start), pt(w.end)) == 0.0
        }) else {
            return;
        };
        let old = self.copper.wires[i].clone();
        let mut first = old.clone();
        first.end = p;
        let mut second = old;
        second.id = WireId::fresh();
        second.start = p;
        out.push(first.id);
        out.push(second.id);
        self.copper.wires[i] = first;
        self.copper.wires.insert(i + 1, second);
    }

    fn lay_wire(
        &mut self,
        s: SignalId,
        layer: usize,
        a: EcadPoint2D,
        b: EcadPoint2D,
        width: i32,
        curve: f64,
    ) -> WireId {
        let id = WireId::fresh();
        self.copper.wires.push(CopperWire {
            id,
            signal: s,
            layer,
            start: a,
            end: b,
            width,
            curve,
            locked: false,
            cap_styles: crate::outline::CapStyles::default(),
        });
        id
    }

    /// `SignalRouting.routePath`: wires through `points` on `layer`, no optimisation
    /// or clearance check.
    pub fn route_path(
        &mut self,
        s: SignalId,
        points: &[EcadPoint2D],
        layer: usize,
        width: i32,
    ) -> Result<SignalRouteResult, EcadError> {
        self.signal_index(s)?;
        if points.len() < 2 {
            return Err(EcadError::caller("at least 2 points are required"));
        }
        for p in points {
            check_point(*p)?;
        }
        if points.windows(2).any(|w| w[0] == w[1]) {
            return Err(EcadError::caller("two consecutive points are equal"));
        }
        self.check_route_layer(layer)?;
        let width = self.route_width(s, width)?;
        let pieces = self.pieces();
        let (first, last) = (points[0], points[points.len() - 1]);
        self.check_route_end(s, first, layer, &pieces)?;
        self.check_route_end(s, last, layer, &pieces)?;
        let mut r = SignalRouteResult::default();
        self.split_at(s, first, layer, &mut r.split_wires);
        self.split_at(s, last, layer, &mut r.split_wires);
        for w in points.windows(2) {
            r.wires
                .push(self.lay_wire(s, layer, w[0], w[1], width, 0.0));
        }
        r.air_wire_count = self.signal_air_wires(s).len();
        Ok(r)
    }

    /// `SignalRouting.routeContacts`: a bent route between two contacts of the
    /// signal, both connecting on `layer`.
    pub fn route_contacts(
        &mut self,
        s: SignalId,
        from: &ContactRef,
        to: &ContactRef,
        layer: usize,
        width: i32,
        bend: BendStyles,
    ) -> Result<SignalRouteResult, EcadError> {
        for c in [from, to] {
            if c.signal != s {
                return Err(EcadError::caller(
                    "the contact does not belong to this signal",
                ));
            }
            if !self.contact_connects_on_layer(c.element, &c.contact, layer) {
                return Err(EcadError::caller(format!(
                    "contact {:?} does not connect on layer {layer}",
                    c.contact
                )));
            }
        }
        let a = self
            .contact_center(from.element, &from.contact)
            .ok_or_else(|| EcadError::caller("the contact has no position"))?;
        let b = self
            .contact_center(to.element, &to.contact)
            .ok_or_else(|| EcadError::caller("the contact has no position"))?;
        self.route_path(s, &bend_points(a, b, bend), layer, width)
    }

    /// `SignalRouting.routeAirWires`: routes the given airwires in order in one
    /// change; an airwire that vanished because of earlier routes is skipped. A
    /// failure names the airwire's index and undoes the call.
    pub fn route_air_wires(
        &mut self,
        s: SignalId,
        wires: &[AirWire],
        layer: usize,
        width: i32,
        bend: BendStyles,
    ) -> Result<SignalRouteResult, EcadError> {
        if wires.is_empty() {
            return Err(EcadError::caller("at least one airwire is required"));
        }
        let before = self.copper.clone();
        let mut total = SignalRouteResult::default();
        for (i, aw) in wires.iter().enumerate() {
            let step = (|| {
                if aw.signal != s {
                    return Err(EcadError::caller("the airwire belongs to another signal"));
                }
                if !aw.start_connects_on_layer(layer) || !aw.end_connects_on_layer(layer) {
                    return Err(EcadError::caller(format!(
                        "the airwire does not connect on layer {layer}"
                    )));
                }
                Ok(())
            })();
            if let Err(e) = step {
                self.copper = before;
                return Err(EcadError::caller(format!("airwire {i}: {}", e.text())));
            }
            let still = self.signal_air_wires(s).iter().any(|x| {
                (x.start == aw.start && x.end == aw.end) || (x.start == aw.end && x.end == aw.start)
            });
            if !still {
                total.skipped_air_wire_count += 1;
                continue;
            }
            match self.route_path(s, &bend_points(aw.start, aw.end, bend), layer, width) {
                Ok(r) => {
                    total.wires.extend(r.wires);
                    total.split_wires.extend(r.split_wires);
                }
                Err(e) => {
                    self.copper = before;
                    return Err(EcadError::caller(format!("airwire {i}: {}", e.text())));
                }
            }
        }
        total.air_wire_count = self.signal_air_wires(s).len();
        Ok(total)
    }

    /// `SignalRouting.createInput`: nothing changes.
    pub fn create_route_input(
        &self,
        s: SignalId,
        start: EcadPoint2D,
        layer: usize,
        width: i32,
    ) -> Result<RouteInput, EcadError> {
        self.signal_index(s)?;
        check_point(start)?;
        Ok(RouteInput {
            signal: s,
            start_point: start,
            start_layer: layer,
            width,
            current_point: start,
            current_layer: layer,
            steps: Vec::new(),
        })
    }

    /// `SignalRouting.route`: executes a route input; each layer change places a via
    /// spanning the two layers.
    pub fn route(
        &mut self,
        s: SignalId,
        input: &RouteInput,
    ) -> Result<SignalRouteResult, EcadError> {
        if input.steps.is_empty() {
            return Err(EcadError::caller("the route input has no step"));
        }
        if input.signal != s {
            return Err(EcadError::caller(
                "the route input was created for another signal",
            ));
        }
        self.check_route_layer(input.start_layer)?;
        let has_via = input
            .steps
            .iter()
            .any(|st| matches!(st, RouteStep::ChangeLayer { .. }));
        if has_via && self.layers.is_locked(VIAS_LAYER) {
            return Err(EcadError::caller("the Vias layer is locked"));
        }
        let before = self.copper.clone();
        let result = self.run_route(s, input);
        if result.is_err() {
            self.copper = before;
        }
        result
    }

    fn run_route(
        &mut self,
        s: SignalId,
        input: &RouteInput,
    ) -> Result<SignalRouteResult, EcadError> {
        let mut r = SignalRouteResult::default();
        let pieces = self.pieces();
        self.check_route_end(s, input.start_point, input.start_layer, &pieces)?;
        self.split_at(s, input.start_point, input.start_layer, &mut r.split_wires);
        let (mut at, mut layer) = (input.start_point, input.start_layer);
        let class_drill = {
            let c = self.copper.signals[self.signal_index(s)?].class;
            self.classes
                .item_by_number(c)
                .map_or(0, crate::layers::Class::drill)
        };
        for st in &input.steps {
            match st {
                RouteStep::Line { to, width } => {
                    let w = self.route_width(s, *width)?;
                    r.wires.push(self.lay_wire(s, layer, at, *to, w, 0.0));
                    at = *to;
                }
                RouteStep::Arc { to, curve, width } => {
                    let w = self.route_width(s, *width)?;
                    r.wires.push(self.lay_wire(s, layer, at, *to, w, *curve));
                    at = *to;
                }
                RouteStep::ChangeLayer {
                    layer: next,
                    drill,
                    diameter,
                } => {
                    self.check_route_layer(*next)?;
                    let drill = if *drill == 0 { class_drill } else { *drill };
                    if drill == 0 {
                        return Err(EcadError::caller(
                            "the drill is 0 and the net class has no drill",
                        ));
                    }
                    let (top, bottom) = self.layer_order(layer, *next);
                    let id = ViaId::fresh();
                    self.copper.vias.push(Via {
                        id,
                        signal: s,
                        center: at,
                        drill,
                        diameter: *diameter,
                        shape: ViaShapes::RoundViaShape,
                        start_layer: top,
                        end_layer: bottom,
                        solder_mask: ViaSolderMasks::AutoViaSolderMask,
                        locked: false,
                    });
                    r.vias.push(id);
                    layer = *next;
                }
            }
        }
        let pieces = self.pieces();
        self.check_route_end(s, at, layer, &pieces)?;
        self.split_at(s, at, layer, &mut r.split_wires);
        r.air_wire_count = self.signal_air_wires(s).len();
        Ok(r)
    }

    /// The two layers in stack order (top first).
    fn layer_order(&self, a: usize, b: usize) -> (usize, usize) {
        let stack = self.copper_layers();
        let ia = stack.iter().position(|l| *l == a).unwrap_or(0);
        let ib = stack.iter().position(|l| *l == b).unwrap_or(0);
        if ia <= ib { (a, b) } else { (b, a) }
    }

    // ------------------------------------------------------------------ vias --

    /// `Vias.add`: a via of a signal; same-signal wires through the centre are not
    /// split.
    pub fn add_via(&mut self, s: SignalId, input: &ViaInput) -> Result<ViaId, EcadError> {
        self.signal_index(s)?;
        check_point(input.center)?;
        if !(1..=64_000_000).contains(&input.drill) {
            return Err(EcadError::caller(format!(
                "the drill {} is outside 1..64000000",
                input.drill
            )));
        }
        if !size_ok(input.diameter) {
            return Err(EcadError::caller(format!(
                "the diameter {} is outside 0..64000000",
                input.diameter
            )));
        }
        if input.solder_mask == ViaSolderMasks::OffsetViaSolderMask {
            return Err(EcadError::caller(
                "a via solder mask must be auto or tented",
            ));
        }
        if self.layers.is_locked(VIAS_LAYER) {
            return Err(EcadError::caller("the Vias layer is locked"));
        }
        let stack = self.copper_layers();
        let (top, bottom) = match (input.start_layer, input.end_layer) {
            (0, 0) => (stack[0], stack[stack.len() - 1]),
            (a, b) => {
                let ia = stack.iter().position(|l| *l == a);
                let ib = stack.iter().position(|l| *l == b);
                match (ia, ib) {
                    (Some(x), Some(y)) if x < y => (a, b),
                    _ => {
                        return Err(EcadError::caller(format!(
                            "layers {a} and {b} are not a via pair of the stack"
                        )));
                    }
                }
            }
        };
        let id = ViaId::fresh();
        self.copper.vias.push(Via {
            id,
            signal: s,
            center: input.center,
            drill: input.drill,
            diameter: input.diameter,
            shape: input.shape,
            start_layer: top,
            end_layer: bottom,
            solder_mask: input.solder_mask,
            locked: false,
        });
        Ok(id)
    }

    /// `Vias.addByCenterDrill`: a round through via.
    pub fn add_via_by_center_drill(
        &mut self,
        s: SignalId,
        center: EcadPoint2D,
        drill: i32,
        diameter: i32,
    ) -> Result<ViaId, EcadError> {
        let mut input = ViaInput::new(center, drill);
        input.diameter = diameter;
        self.add_via(s, &input)
    }

    /// `Via.deleteMe`: refused while locked or the Vias layer is locked. When the via
    /// was its signal's only remaining object the signal goes too.
    pub fn delete_via(&mut self, v: ViaId) -> Result<(), EcadError> {
        let via = self
            .copper
            .vias
            .iter()
            .find(|x| x.id == v)
            .ok_or_else(|| EcadError::caller("the via does not exist on this board"))?;
        if via.locked || self.layers.is_locked(VIAS_LAYER) {
            return Err(EcadError::caller("the via is locked"));
        }
        let s = via.signal;
        self.copper.vias.retain(|x| x.id != v);
        self.drop_signal_if_empty(s);
        Ok(())
    }

    fn drop_signal_if_empty(&mut self, s: SignalId) {
        let c = &self.copper;
        let empty = !c.wires.iter().any(|w| w.signal == s)
            && !c.vias.iter().any(|v| v.signal == s)
            && !c.pours.iter().any(|p| p.signal == s)
            && !c.contacts.iter().any(|x| x.signal == s);
        if empty {
            self.copper.signals.retain(|x| x.id != s);
        }
    }

    /// `Via.locked` setter.
    pub fn set_via_locked(&mut self, v: ViaId, locked: bool) -> Result<(), EcadError> {
        self.via_mut(v)?.locked = locked;
        Ok(())
    }

    /// `Via.center` setter: refused while locked or the Vias layer is locked.
    pub fn set_via_center(&mut self, v: ViaId, c: EcadPoint2D) -> Result<(), EcadError> {
        check_point(c)?;
        let vias_locked = self.layers.is_locked(VIAS_LAYER);
        let via = self.via_mut(v)?;
        if via.locked || vias_locked {
            return Err(EcadError::caller("the via is locked"));
        }
        via.center = c;
        Ok(())
    }

    /// `Via.drill` setter (allowed while locked).
    pub fn set_via_drill(&mut self, v: ViaId, drill: i32) -> Result<(), EcadError> {
        if !(1..=64_000_000).contains(&drill) {
            return Err(EcadError::caller(format!(
                "the drill {drill} is outside 1..64000000"
            )));
        }
        self.via_mut(v)?.drill = drill;
        Ok(())
    }

    /// `Via.diameter` setter (allowed while locked; 0 = the minimum from the rules).
    pub fn set_via_diameter(&mut self, v: ViaId, diameter: i32) -> Result<(), EcadError> {
        if !size_ok(diameter) {
            return Err(EcadError::caller(format!(
                "the diameter {diameter} is outside 0..64000000"
            )));
        }
        self.via_mut(v)?.diameter = diameter;
        Ok(())
    }

    /// `Via.shape` setter (allowed while locked).
    pub fn set_via_shape(&mut self, v: ViaId, shape: ViaShapes) -> Result<(), EcadError> {
        self.via_mut(v)?.shape = shape;
        Ok(())
    }

    /// `Via.solderMask` setter: auto or tented.
    pub fn set_via_solder_mask(&mut self, v: ViaId, mask: ViaSolderMasks) -> Result<(), EcadError> {
        if mask == ViaSolderMasks::OffsetViaSolderMask {
            return Err(EcadError::caller(
                "a via solder mask cannot be set to offset",
            ));
        }
        self.via_mut(v)?.solder_mask = mask;
        Ok(())
    }

    fn via_mut(&mut self, v: ViaId) -> Result<&mut Via, EcadError> {
        self.copper
            .vias
            .iter_mut()
            .find(|x| x.id == v)
            .ok_or_else(|| EcadError::caller("the via does not exist on this board"))
    }

    // ----------------------------------------------------------------- pours --

    /// `PolyPours.add`: a closed outline of at least 3 vertices, consecutive vertices
    /// different, the last not equal to the first; vertices are kept as given.
    pub fn add_pour(
        &mut self,
        s: SignalId,
        input: &PolyPourInput,
    ) -> Result<PolyPourId, EcadError> {
        self.signal_index(s)?;
        let v = &input.vertices;
        if v.len() < 3 {
            return Err(EcadError::caller("a pour needs at least 3 vertices"));
        }
        for p in v {
            check_point(*p)?;
        }
        if v.windows(2).any(|w| w[0] == w[1]) || v[0] == v[v.len() - 1] {
            return Err(EcadError::caller(
                "consecutive vertices must differ and the last must not equal the first",
            ));
        }
        self.check_route_layer(input.layer)?;
        for (what, x) in [
            ("width", input.width),
            ("spacing", input.spacing),
            ("thermal width", input.thermal_width),
        ] {
            if !(1..=64_000_000).contains(&x) {
                return Err(EcadError::caller(format!(
                    "the {what} {x} is outside 1..64000000"
                )));
            }
        }
        if !size_ok(input.isolate) {
            return Err(EcadError::caller(format!(
                "the isolation {} is outside 0..64000000",
                input.isolate
            )));
        }
        if !(1..=6).contains(&input.rank) {
            return Err(EcadError::caller(format!(
                "the rank {} is outside 1..6",
                input.rank
            )));
        }
        let id = PolyPourId::fresh();
        self.copper.pours.push(PolyPour {
            id,
            signal: s,
            layer: input.layer,
            vertices: v.clone(),
            width: input.width,
            isolate: input.isolate,
            rank: input.rank,
            fill_style: input.fill_style,
            spacing: (input.fill_style == PolyPourFillStyles::HatchPolyPourFillStyle)
                .then_some(input.spacing),
            connection_style: input.connection_style,
            thermal_width: input.thermal_width,
            orphans: input.orphans,
            fast_fill: input.fast_fill,
            fill_visible: true,
            locked: false,
        });
        Ok(id)
    }

    /// `PolyPours.addByVertices` (width 0 → 6 mil).
    pub fn add_pour_by_vertices(
        &mut self,
        s: SignalId,
        vertices: &[EcadPoint2D],
        layer: usize,
        width: i32,
        isolate: i32,
    ) -> Result<PolyPourId, EcadError> {
        let mut input = PolyPourInput::new(vertices.to_vec(), layer);
        if width != 0 {
            input.width = width;
        }
        input.isolate = isolate;
        self.add_pour(s, &input)
    }

    /// `PolyPour.deleteMe`: never splits the signal; the last pour of an otherwise
    /// empty signal removes the signal.
    pub fn delete_pour(&mut self, id: PolyPourId) -> Result<(), EcadError> {
        let p = self
            .copper
            .pours
            .iter()
            .find(|p| p.id == id)
            .ok_or_else(|| EcadError::caller("the pour does not exist on this board"))?;
        if p.locked || self.layers.is_locked(p.layer) {
            return Err(EcadError::caller("the pour is locked or on a locked layer"));
        }
        let s = p.signal;
        self.copper.pours.retain(|p| p.id != id);
        self.drop_signal_if_empty(s);
        Ok(())
    }

    /// `PolyPour.layer` setter: an unlocked copper layer of the stack.
    pub fn set_pour_layer(&mut self, id: PolyPourId, layer: usize) -> Result<(), EcadError> {
        self.check_route_layer(layer)?;
        self.pour_mut(id)?.layer = layer;
        Ok(())
    }

    /// `PolyPour.rank` setter (1..6).
    pub fn set_pour_rank(&mut self, id: PolyPourId, rank: i32) -> Result<(), EcadError> {
        if !(1..=6).contains(&rank) {
            return Err(EcadError::caller(format!(
                "the rank {rank} is outside 1..6"
            )));
        }
        self.pour_mut(id)?.rank = rank;
        Ok(())
    }

    /// `PolyPour.fillStyle` setter; hatching sets the spacing a never-hatched pour
    /// reported.
    pub fn set_pour_fill_style(
        &mut self,
        id: PolyPourId,
        style: PolyPourFillStyles,
    ) -> Result<(), EcadError> {
        let p = self.pour_mut(id)?;
        p.fill_style = style;
        if style == PolyPourFillStyles::HatchPolyPourFillStyle && p.spacing.is_none() {
            p.spacing = Some(DEFAULT_POUR_SPACING);
        }
        Ok(())
    }

    fn pour_mut(&mut self, id: PolyPourId) -> Result<&mut PolyPour, EcadError> {
        self.copper
            .pours
            .iter_mut()
            .find(|p| p.id == id)
            .ok_or_else(|| EcadError::caller("the pour does not exist on this board"))
    }

    // ------------------------------------------------------------------- DRC --

    /// `Board.runDrc`: checks the copper against the design rules and stores the
    /// findings as the board's errors (see the module documentation).
    pub fn run_drc(&mut self) -> &[Error] {
        let errors = self.drc_findings();
        self.set_drc_results(errors);
        self.errors()
    }

    fn drc_findings(&self) -> Vec<Error> {
        let mut out: Vec<Finding> = Vec::new();
        let pieces = self.pieces();
        let class_of = |s: Option<SignalId>| -> Option<&crate::layers::Class> {
            let s = s?;
            let c = self.copper.signal(s)?.class;
            self.classes.item_by_number(c)
        };
        self.copper_width_findings(&mut out);
        // Drill Size.
        let min_drill = rule_len(self, "msDrill", 0.35);
        for p in &pieces {
            if let Some((c, d)) = p.drill {
                let need = min_drill.max(class_of(p.signal).map_or(0, crate::layers::Class::drill));
                if d < need {
                    out.push(Finding::new(
                        rule::DRILL_SIZE,
                        p.layers.first().copied().unwrap_or(1),
                        vec![drill_polygon(c, d)],
                        format!("{d} < {need}"),
                    ));
                }
            }
        }
        // Overlap and Copper Clearance.
        for (i, a) in pieces.iter().enumerate() {
            for b in &pieces[i + 1..] {
                if a.signal.is_some() && a.signal == b.signal {
                    continue;
                }
                if same_element_contacts(&a.kind, &b.kind)
                    && a.signal.is_none()
                    && b.signal.is_none()
                {
                    continue;
                }
                let shared: Vec<usize> = a
                    .layers
                    .iter()
                    .copied()
                    .filter(|l| b.layers.contains(l))
                    .collect();
                if shared.is_empty() {
                    continue;
                }
                let gap = a.shape.gap(&b.shape);
                let kinds = clearance_rule(&a.kind, &b.kind);
                let mut need = rule_len(self, kinds, 6.0 * MIL);
                for s in [a.signal, b.signal] {
                    need = need.max(class_of(s).map_or(0, crate::layers::Class::clearance));
                }
                // One finding per shared layer: the original checks layer by layer.
                for layer in shared {
                    let marks = vec![shape_polygon(&a.shape), shape_polygon(&b.shape)];
                    if gap <= 0.0 {
                        out.push(Finding::new(rule::OVERLAP, layer, marks, String::new()));
                    } else if gap < f64::from(need) {
                        out.push(Finding::new(
                            rule::COPPER_CLEARANCE,
                            layer,
                            marks,
                            format!("{gap:.0} < {need}"),
                        ));
                    }
                }
            }
        }
        // Board Outline Clearance.
        let dim = rule_len(self, "mdCopperDimension", 40.0 * MIL);
        if dim > 0 {
            let outline: Vec<Shape> = self
                .wires()
                .iter()
                .filter(|w| w.layer() == DIMENSION_LAYER)
                .map(|w| Shape::Capsule {
                    a: pt(w.start()),
                    b: pt(w.end()),
                    r: f64::from(w.width()) / 2.0,
                })
                .collect();
            for p in &pieces {
                for o in &outline {
                    if p.shape.gap(o) < f64::from(dim) {
                        let layer = p.layers.first().copied().unwrap_or(1);
                        out.push(Finding::new(
                            rule::BOARD_OUTLINE_CLEARANCE,
                            layer,
                            vec![shape_polygon(&p.shape)],
                            String::new(),
                        ));
                        break;
                    }
                }
            }
        }
        // Drill Clearance.
        let md = f64::from(rule_len(self, "mdDrill", 6.0 * MIL));
        let drills: Vec<(P, i32)> = pieces.iter().filter_map(|p| p.drill).collect();
        for (i, (a, da)) in drills.iter().enumerate() {
            for (b, db) in &drills[i + 1..] {
                let gap = dist(*a, *b) - f64::from(*da) / 2.0 - f64::from(*db) / 2.0;
                if gap < md {
                    out.push(Finding::new(
                        rule::DRILL_CLEARANCE,
                        0,
                        vec![drill_polygon(*a, *da), drill_polygon(*b, *db)],
                        String::new(),
                    ));
                }
            }
        }
        // Air Wire.
        for aw in self.air_wires() {
            let mut f = Finding::new(
                rule::AIR_WIRE,
                aw.start_layers.first().copied().unwrap_or(1),
                vec![vec![(aw.start.x(), aw.start.y()), (aw.end.x(), aw.end.y())]],
                String::new(),
            );
            f.airwire = true;
            out.push(f);
        }
        // `maxErrors` is stored, read and written with the rules but no check reads
        // it: every finding is kept.
        out.into_iter()
            .enumerate()
            .map(|(i, f)| f.into_error(i))
            .collect()
    }
}

impl Board {
    /// The context the rule scopes are read in on this board: its copper stack,
    /// via types, named classes and layers, signals and elements.
    #[must_use]
    pub fn scope_context(&self) -> crate::scope::ScopeContext {
        let l16 = |l: usize| u16::try_from(l).unwrap_or(u16::MAX);
        let copper: Vec<u16> = self.copper_layers().into_iter().map(l16).collect();
        let outer = (
            copper.first().copied().unwrap_or(1),
            copper.last().copied().unwrap_or(16),
        );
        crate::scope::ScopeContext {
            outer,
            used_layers: copper.clone(),
            micro_via_drill: None,
            default_drill: rule_len(self, "msDrill", 0.35),
            via_pairs: self
                .stackup
                .via_types()
                .iter()
                .map(|t| crate::scope::ViaPair {
                    pair: (t.first_layer, t.last_layer),
                    alternate: t.alternate,
                    micro: t.kind == crate::stackup::ViaKind::Micro,
                })
                .collect(),
            classes: (0..self.classes.count())
                .filter_map(|i| self.classes.item(i))
                .filter(|c| !c.name().is_empty())
                .map(|c| i32::try_from(c.number()).unwrap_or(i32::MAX))
                .collect(),
            layers: self
                .layers
                .iter()
                .filter(|l| !l.name().is_empty())
                .map(|l| l16(l.number()))
                .collect(),
            signal_layers: copper,
            signals: self
                .copper
                .signals
                .iter()
                .map(|s| s.name().to_owned())
                .collect(),
            elements: self
                .elements()
                .iter()
                .map(|e| e.name().to_owned())
                .collect(),
            has_document: true,
        }
    }

    /// Whether each end of a wire meets another wire of the board on its layer, as
    /// the board's point index answers it: any other wire, of any signal or none,
    /// with an end at the point on the same layer (airwires are not wires here).
    /// `skip` is the wire itself: `(true, i)` the i-th copper wire, `(false, i)`
    /// the i-th board wire.
    fn wire_ends_joined(
        &self,
        layer: usize,
        start: EcadPoint2D,
        end: EcadPoint2D,
        skip: (bool, usize),
    ) -> (bool, bool) {
        let meets =
            |p: EcadPoint2D| {
                self.copper.wires.iter().enumerate().any(|(i, o)| {
                    skip != (true, i) && o.layer == layer && (o.start == p || o.end == p)
                }) || self.wires().iter().enumerate().any(|(i, o)| {
                    skip != (false, i) && o.layer() == layer && (o.start() == p || o.end() == p)
                })
            };
        (meets(start), meets(end))
    }

    /// The layers the Copper Width rule takes objects on: the stack's copper layers
    /// and the Pads, Vias and Unrouted layers (17, 18, 19).
    fn copper_width_layer(&self, layer: usize) -> bool {
        (17..=19).contains(&layer) || self.copper_layers().contains(&layer)
    }

    /// A wire's Copper Width finding, when it fails `min`.
    fn wire_width_finding(
        &self,
        shape: crate::outline::WireShape,
        layer: usize,
        curve: f64,
        skip: (bool, usize),
        min: i32,
        truetype: bool,
    ) -> Option<Finding> {
        use crate::width::{WidthObject, WidthVerdict, copper_width};
        if copper_width(min, &WidthObject::Wire(shape), truetype) != WidthVerdict::Fail {
            return None;
        }
        let at = |p: (i32, i32)| EcadPoint2D::create(p.0, p.1);
        let caps = crate::outline::wire_caps(
            shape.styles.end_cap,
            shape.styles.join,
            shape.styles.setting,
            Some(self.wire_ends_joined(layer, at(shape.start), at(shape.end), skip)),
            curve,
        );
        let marks =
            crate::drcpoly::marker_polygons(&crate::outline::wire_outline(&shape, 0, 2, caps));
        Some(Finding::new(
            rule::COPPER_WIDTH,
            layer,
            marks,
            format!("{} < {}", shape.width, min),
        ))
    }

    /// The SMD roundness the design rules ask for.
    fn smd_roundness_rules(&self) -> crate::outline::SmdRoundness {
        crate::outline::SmdRoundness {
            fraction: rule_num(self, "srRoundness", 0.0),
            minimum: rule_len(self, "srMinRoundness", 0.0),
            maximum: rule_len(self, "srMaxRoundness", 0.0),
        }
    }

    /// Copper Width: each object is measured against the first Copper Width rule
    /// that applies to it ([`crate::width`]); a failure is marked by the object's
    /// outline on its layer.
    ///
    /// Objects are taken in the order the original's DRC visits the board: its
    /// own drawing objects first (the board's wires), then each element's
    /// children (its SMDs), then each signal's children (its wires, in the order
    /// they were made). The rule takes only objects on the copper layers or on
    /// layers 17 to 19.
    fn copper_width_findings(&self, out: &mut Vec<Finding>) {
        use crate::width::{WidthObject, WidthVerdict, copper_width};
        let kind = crate::rule::RuleKind(7);
        let ctx = self.scope_context();
        let truetype =
            |r: &crate::rule::Rule| r.options & crate::rules::RuleOption::APPLY_TO_TRUETYPE.0 != 0;
        let mut found: Vec<Finding> = Vec::new();
        // The board's own objects, in the order they were made.
        enum Plain {
            Wire(usize),
            Rect(usize),
            Text(usize),
        }
        let mut plain: Vec<(u64, Plain)> = Vec::new();
        plain.extend(
            self.wires()
                .iter()
                .enumerate()
                .map(|(i, w)| (w.id().value(), Plain::Wire(i))),
        );
        plain.extend(
            self.objects
                .rectangles()
                .iter()
                .enumerate()
                .map(|(i, r)| (r.id().value(), Plain::Rect(i))),
        );
        plain.extend(
            self.objects
                .texts()
                .iter()
                .enumerate()
                .map(|(i, t)| (t.id().value(), Plain::Text(i))),
        );
        plain.sort_by_key(|(id, _)| *id);
        for (_, item) in plain {
            match item {
                Plain::Wire(i) => {
                    let w = &self.wires()[i];
                    if !self.copper_width_layer(w.layer()) {
                        continue;
                    }
                    let obj = scope_facts::plain_wire(w);
                    let Some(r) = self.rules.select_one(kind, &obj, &ctx) else {
                        continue;
                    };
                    found.extend(self.wire_width_finding(
                        w.shape(),
                        w.layer(),
                        w.curve(),
                        (false, i),
                        r.value.unwrap_or(0),
                        truetype(r),
                    ));
                }
                Plain::Rect(i) => {
                    let rc = &self.objects.rectangles()[i];
                    if !self.copper_width_layer(rc.layer()) {
                        continue;
                    }
                    let obj = scope_facts::rectangle(rc);
                    let Some(r) = self.rules.select_one(kind, &obj, &ctx) else {
                        continue;
                    };
                    let min = r.value.unwrap_or(0);
                    let (a, b) = (rc.lower_left(), rc.upper_right());
                    let (a, b) = ((a.x(), a.y()), (b.x(), b.y()));
                    if copper_width(min, &WidthObject::Rectangle { a, b }, truetype(r))
                        != WidthVerdict::Fail
                    {
                        continue;
                    }
                    let steps = crate::outline::round(rc.angle() / 360.0 * 4096.0) & 0xfff;
                    let marks =
                        crate::drcpoly::marker_polygons(&crate::outline::rectangle_outline(
                            a,
                            b,
                            u16::try_from(steps).unwrap_or(0),
                            0,
                            2,
                        ));
                    found.push(Finding::new(
                        rule::COPPER_WIDTH,
                        rc.layer(),
                        marks,
                        format!("{} < {}", (b.0 - a.0).abs().min((b.1 - a.1).abs()), min),
                    ));
                }
                Plain::Text(i) => {
                    let t = &self.objects.texts()[i];
                    if !self.copper_width_layer(t.layer()) {
                        continue;
                    }
                    let vector =
                        self.drc_text_mode() != 0 || t.font() == crate::enums::Fonts::VectorFont;
                    let pos = (t.position().x(), t.position().y());
                    let obj = scope_facts::text(
                        u16::try_from(t.layer()).unwrap_or(u16::MAX),
                        (pos.0, pos.1, pos.0, pos.1),
                    );
                    // The rule's side refuses a text in another font unless it
                    // applies to TrueType text.
                    let Some(r) = self.rules.select_one(kind, &obj, &ctx) else {
                        continue;
                    };
                    if !vector && !truetype(r) {
                        continue;
                    }
                    let min = r.value.unwrap_or(0);
                    let text = WidthObject::Text {
                        empty: t.value().is_empty(),
                        size: t.size(),
                        ratio: u8::try_from(t.ratio().clamp(0, 255)).unwrap_or(0),
                        vector_font: vector,
                    };
                    // A text in another font is measured from its drawn outline,
                    // which waits on the font model.
                    if copper_width(min, &text, truetype(r)) != WidthVerdict::Fail {
                        continue;
                    }
                    // Until texts have outlines, the marker is the text's anchor.
                    found.push(Finding::new(
                        rule::COPPER_WIDTH,
                        t.layer(),
                        vec![vec![pos]],
                        format!("{} < {}", t.ratio() * t.size() / 100, min),
                    ));
                }
            }
        }
        let roundness = self.smd_roundness_rules();
        for el in self.elements() {
            let Some((_, pkg)) = self.element_package(el.id()) else {
                continue;
            };
            let o = (f64::from(el.x()), f64::from(el.y()));
            let (ang, mir) = (el.angle(), el.mirror());
            for smd in pkg.smds() {
                let layer = if (smd.layer() == 1) != mir { 1 } else { 16 };
                if !self.copper_width_layer(layer) {
                    continue;
                }
                let Some(obj) = self.contact_scope_facts(el.id(), smd.name()) else {
                    continue;
                };
                let Some(r) = self.rules.select_one(kind, &obj, &ctx) else {
                    continue;
                };
                let min = r.value.unwrap_or(0);
                let (dx, dy) = (smd.width(), smd.height());
                if copper_width(min, &WidthObject::Smd { dx, dy }, truetype(r))
                    != WidthVerdict::Fail
                {
                    continue;
                }
                let c = place(pt(smd.center()), ang, mir, o);
                let steps = crate::outline::round((ang + smd.angle()) / 360.0 * 4096.0) & 0xfff;
                let flags = u16::try_from(steps).unwrap_or(0) | if mir { 0x1000 } else { 0 };
                let own = u8::try_from(smd.roundness().clamp(0, 100)).unwrap_or(0);
                let geometry = crate::outline::SmdGeometry {
                    at: (round_half_away(c.0), round_half_away(c.1)),
                    dx,
                    dy,
                    roundness: crate::outline::smd_roundness(&roundness, false, dx, dy, own),
                    flags,
                };
                let marks = crate::drcpoly::marker_polygons(&crate::outline::smd_outline(
                    &geometry,
                    crate::outline::ContactLayer::Copper,
                    0,
                    2,
                ));
                found.push(Finding::new(
                    rule::COPPER_WIDTH,
                    layer,
                    marks,
                    format!("{} < {}", dx.min(dy), min),
                ));
            }
        }
        for sig in &self.copper.signals {
            for (i, w) in self.copper.wires.iter().enumerate() {
                if w.signal != sig.id || !self.copper_width_layer(w.layer) {
                    continue;
                }
                let obj = scope_facts::wire(w, sig);
                let Some(r) = self.rules.select_one(kind, &obj, &ctx) else {
                    continue;
                };
                found.extend(self.wire_width_finding(
                    w.shape(),
                    w.layer,
                    w.curve,
                    (true, i),
                    r.value.unwrap_or(0),
                    truetype(r),
                ));
            }
        }
        out.extend(found);
    }
}

fn same_element_contacts(a: &PieceKind, b: &PieceKind) -> bool {
    let el = |k: &PieceKind| match k {
        PieceKind::Pad(e, _) | PieceKind::Smd(e, _) => Some(*e),
        _ => None,
    };
    el(a).is_some() && el(a) == el(b)
}

/// The legacy clearance parameter between two kinds of copper.
fn clearance_rule(a: &PieceKind, b: &PieceKind) -> &'static str {
    use PieceKind as K;
    let rank = |k: &PieceKind| match k {
        K::Wire(_) | K::Pour(_) => 0,
        K::Pad(..) => 1,
        K::Smd(..) => 2,
        K::Via(_) => 3,
    };
    let (x, y) = if rank(a) <= rank(b) {
        (rank(a), rank(b))
    } else {
        (rank(b), rank(a))
    };
    match (x, y) {
        (0, 0) => "mdWireWire",
        (0, 1 | 2) => "mdWirePad",
        (0, 3) => "mdWireVia",
        (1, 1) => "mdPadPad",
        (1, 2) => "mdSmdPad",
        (1, 3) => "mdPadVia",
        (2, 2) => "mdSmdSmd",
        (2, 3) => "mdSmdVia",
        _ => "mdViaVia",
    }
}

struct Finding {
    type_number: i32,
    layer: usize,
    polygons: Vec<Vec<(i32, i32)>>,
    description: String,
    airwire: bool,
}

impl Finding {
    fn new(type_number: i32, layer: usize, polygons: Vec<Vec<(i32, i32)>>, detail: String) -> Self {
        #[allow(clippy::cast_sign_loss)]
        let name = RULE_TYPES[type_number as usize];
        let description = if detail.is_empty() {
            name.to_owned()
        } else {
            format!("{name}: {detail}")
        };
        Self {
            type_number,
            layer,
            polygons,
            description,
            airwire: false,
        }
    }

    fn into_error(self, id: usize) -> Error {
        let (x, y) = centre(&self.polygons);
        let layer = u16::try_from(self.layer).unwrap_or(0);
        Error {
            id,
            code: self.type_number,
            description: self.description,
            layer: i32::from(layer),
            signature: signature(self.type_number, layer, &self.polygons, 0),
            state: ErrorStates::ActiveErrorState,
            error_type: if self.airwire {
                ErrorTypes::AirwireErrorType
            } else {
                ErrorTypes::FailureErrorType
            },
            x,
            y,
            ..Error::default()
        }
    }
}

/// The marker polygon of a piece of copper: round copper through [`circle`] at the
/// default tolerance, a wire as the band between its ends, a polygon as it is.
fn shape_polygon(shape: &Shape) -> Vec<(i32, i32)> {
    let r = |p: P| (round_half_away(p.0), round_half_away(p.1));
    match shape {
        Shape::Capsule { a, b, r: rad } if a == b => circle(
            round_half_away(a.0),
            round_half_away(a.1),
            round_half_away(rad * 2.0),
            -1,
            0.0,
            0,
        ),
        Shape::Capsule { a, b, r: rad } => {
            let len = dist(*a, *b);
            let (nx, ny) = (-(b.1 - a.1) / len * rad, (b.0 - a.0) / len * rad);
            vec![
                r((a.0 + nx, a.1 + ny)),
                r((b.0 + nx, b.1 + ny)),
                r((b.0 - nx, b.1 - ny)),
                r((a.0 - nx, a.1 - ny)),
            ]
        }
        Shape::Polygon(v) => v.iter().map(|p| r(*p)).collect(),
    }
}

fn drill_polygon(c: P, d: i32) -> Vec<(i32, i32)> {
    circle(round_half_away(c.0), round_half_away(c.1), d, -1, 0.0, 0)
}

// -------------------------------------------------------------- airwires --

fn touches(a: &Piece, b: &Piece) -> bool {
    if !a.layers.iter().any(|l| b.layers.contains(l)) {
        return false;
    }
    a.anchors.iter().any(|p| b.shape.contains(*p)) || b.anchors.iter().any(|p| a.shape.contains(*p))
}

fn air_wires(s: SignalId, pieces: &[Piece]) -> Vec<AirWire> {
    let n = pieces.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], i: usize) -> usize {
        let mut r = i;
        while p[r] != r {
            r = p[r];
        }
        let mut c = i;
        while p[c] != r {
            let next = p[c];
            p[c] = r;
            c = next;
        }
        r
    }
    for i in 0..n {
        for j in i + 1..n {
            if touches(&pieces[i], &pieces[j]) {
                let (a, b) = (find(&mut parent, i), find(&mut parent, j));
                if a != b {
                    parent[b.max(a)] = a.min(b);
                }
            }
        }
    }
    let mut groups: Vec<Vec<usize>> = Vec::new();
    let mut root_of: Vec<Option<usize>> = vec![None; n];
    for i in 0..n {
        let r = find(&mut parent, i);
        match root_of[r] {
            Some(g) => groups[g].push(i),
            None => {
                root_of[r] = Some(groups.len());
                groups.push(vec![i]);
            }
        }
    }
    let mut out = Vec::new();
    if groups.len() < 2 {
        return out;
    }
    let mut in_tree = vec![false; groups.len()];
    in_tree[0] = true;
    for _ in 1..groups.len() {
        let mut best: Option<(f64, usize, usize, P, usize, P)> = None;
        for g in groups
            .iter()
            .enumerate()
            .filter(|(i, _)| in_tree[*i])
            .map(|(_, g)| g)
        {
            for (hj, h) in groups.iter().enumerate().filter(|(i, _)| !in_tree[*i]) {
                for &pa in g {
                    for &pb in h {
                        for &a in &pieces[pa].anchors {
                            for &b in &pieces[pb].anchors {
                                let d = dist(a, b);
                                if best.as_ref().is_none_or(|x| d < x.0) {
                                    best = Some((d, hj, pa, a, pb, b));
                                }
                            }
                        }
                    }
                }
            }
        }
        let Some((_, joined, pa, a, pb, b)) = best else {
            break;
        };
        in_tree[joined] = true;
        let contact = |p: &Piece| match &p.kind {
            PieceKind::Pad(e, c) | PieceKind::Smd(e, c) => Some((*e, c.clone())),
            _ => None,
        };
        out.push(AirWire {
            signal: s,
            start: round_point(a),
            end: round_point(b),
            start_layers: pieces[pa].layers.clone(),
            end_layers: pieces[pb].layers.clone(),
            start_contact: contact(&pieces[pa]),
            end_contact: contact(&pieces[pb]),
        });
    }
    out
}

/// The scope facts of a board object, for the design-rule scopes.
pub mod scope_facts {
    use super::{CopperWire, PolyPour, Signal, Via};
    use crate::scope::{ObjectKind, ScopeObject, ViaSpan};

    fn layer(l: usize) -> u16 {
        u16::try_from(l).unwrap_or(u16::MAX)
    }

    fn base(kind: ObjectKind, object_type: i32, signal: &Signal) -> ScopeObject {
        ScopeObject {
            kind,
            object_type,
            layer: None,
            on_layers: Vec::new(),
            span: None,
            signal: Some((
                signal.name().to_owned(),
                i32::try_from(signal.net_class()).unwrap_or(i32::MAX),
            )),
            element: None,
            element_attribute: None,
            via: None,
            ringless_layers: Vec::new(),
            bounds: (0, 0, 0, 0),
        }
    }

    /// A copper wire: on its layer, bounded by its ends widened by half its width.
    #[must_use]
    pub fn wire(w: &CopperWire, signal: &Signal) -> ScopeObject {
        let mut o = base(ObjectKind::Wire, 56, signal);
        o.layer = Some(layer(w.layer()));
        o.on_layers = vec![layer(w.layer())];
        let h = w.width() / 2;
        let (a, b) = (w.start(), w.end());
        o.bounds = (
            a.x().min(b.x()) - h,
            a.y().min(b.y()) - h,
            a.x().max(b.x()) + h,
            a.y().max(b.y()) + h,
        );
        o
    }

    /// A via: spanning its layers, bounded by its diameter.
    #[must_use]
    pub fn via(v: &Via, signal: &Signal) -> ScopeObject {
        let mut o = base(ObjectKind::Via, 54, signal);
        let (s, e) = (layer(v.start_layer()), layer(v.end_layer()));
        let span: Vec<u16> = (s.min(e)..=s.max(e)).collect();
        o.on_layers.clone_from(&span);
        o.span = Some(span);
        o.via = Some(ViaSpan {
            start: s,
            end: e,
            drill: v.drill(),
        });
        let (c, r) = (v.center(), v.diameter() / 2);
        o.bounds = (c.x() - r, c.y() - r, c.x() + r, c.y() + r);
        o
    }

    fn plain(
        kind: ObjectKind,
        object_type: i32,
        layer: u16,
        bounds: (i32, i32, i32, i32),
    ) -> ScopeObject {
        ScopeObject {
            kind,
            object_type,
            layer: Some(layer),
            on_layers: vec![layer],
            span: None,
            signal: None,
            element: None,
            element_attribute: None,
            via: None,
            ringless_layers: Vec::new(),
            bounds,
        }
    }

    /// A wire of the board's own drawing (no signal): on its layer, bounded by its
    /// ends widened by half its width.
    #[must_use]
    pub fn plain_wire(w: &crate::board::BoardWire) -> ScopeObject {
        let l = layer(w.layer());
        let h = w.width() / 2;
        let (a, b) = (w.start(), w.end());
        plain(
            ObjectKind::Wire,
            56,
            l,
            (
                a.x().min(b.x()) - h,
                a.y().min(b.y()) - h,
                a.x().max(b.x()) + h,
                a.y().max(b.y()) + h,
            ),
        )
    }

    /// A rectangle of the board's own drawing: on its layer, bounded by its corners.
    #[must_use]
    pub fn rectangle(r: &crate::primitives::Rectangle) -> ScopeObject {
        let (a, b) = (r.lower_left(), r.upper_right());
        plain(
            ObjectKind::Other,
            44,
            layer(r.layer()),
            (
                a.x().min(b.x()),
                a.y().min(b.y()),
                a.x().max(b.x()),
                a.y().max(b.y()),
            ),
        )
    }

    /// A free text on a layer with the bounds of its drawn box.
    #[must_use]
    pub fn text(layer: u16, bounds: (i32, i32, i32, i32)) -> ScopeObject {
        plain(ObjectKind::Text, 52, layer, bounds)
    }

    /// An element's attribute text: the element, the attribute name, its layer and
    /// the bounds of its drawn box.
    #[must_use]
    pub fn attribute(
        element: &str,
        name: &str,
        layer: u16,
        bounds: (i32, i32, i32, i32),
    ) -> ScopeObject {
        let mut o = plain(ObjectKind::Attribute, 1, layer, bounds);
        o.element = Some(element.to_owned());
        o.element_attribute = Some(name.to_owned());
        o
    }

    /// A copper pour: on its layer, bounded by its outline.
    #[must_use]
    pub fn pour(p: &PolyPour, signal: &Signal) -> ScopeObject {
        let mut o = base(ObjectKind::Pour, 42, signal);
        o.layer = Some(layer(p.layer()));
        o.on_layers = vec![layer(p.layer())];
        let v = p.vertices();
        if let Some(f) = v.first() {
            let mut b = (f.x(), f.y(), f.x(), f.y());
            for q in v {
                b = (
                    b.0.min(q.x()),
                    b.1.min(q.y()),
                    b.2.max(q.x()),
                    b.3.max(q.y()),
                );
            }
            o.bounds = b;
        }
        o
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::library::{Library, PadInput, SmdInput};
    use crate::units::mil2u;

    fn p(x: i32, y: i32) -> EcadPoint2D {
        EcadPoint2D::create(x, y)
    }

    /// A board with two placed resistors (pads 1 and 2, 100 mil apart, 32 mil
    /// drill, 60 mil diameter) and one signal joining R1.2 and R2.1.
    fn board() -> (Board, SignalId, ElementId, ElementId) {
        let mut lib = Library::new("lib");
        let pkg = lib.add_package("R", "").unwrap();
        for (n, x) in [("1", -mil2u(50.0)), ("2", mil2u(50.0))] {
            let mut pi = PadInput::new(n, p(x, 0), mil2u(32.0));
            pi.diameter = mil2u(60.0);
            lib.add_pad_inputs(pkg, &[pi]).unwrap();
        }
        let mut b = Board::new("b");
        b.add_package(lib.package(pkg).unwrap().clone());
        let r1 = b.insert_element("R1", "1k", "R", false, p(0, 0)).unwrap();
        let r2 = b
            .insert_element("R2", "1k", "R", false, p(mil2u(500.0), 0))
            .unwrap();
        let s = b.add_signal("N1", None).unwrap();
        b.connect_contact(s, r1, "2").unwrap();
        b.connect_contact(s, r2, "1").unwrap();
        (b, s, r1, r2)
    }

    #[test]
    fn contacts_follow_the_element_placement() {
        let (mut b, _, r1, _) = board();
        assert_eq!(b.contact_center(r1, "2"), Some(p(mil2u(50.0), 0)));
        b.set_element_angle(r1, 90.0).unwrap();
        assert_eq!(b.contact_center(r1, "2"), Some(p(0, mil2u(50.0))));
        b.set_element_angle(r1, 0.0).unwrap();
        b.set_element_mirror(r1, true).unwrap();
        // Mirroring turns the element by 180° and flips x: pad 2 lands back on +x.
        assert_eq!(b.contact_center(r1, "2"), Some(p(mil2u(50.0), 0)));
        assert!(b.contact_connects_on_layer(r1, "2", 16));
        assert_eq!(
            b.contact_ref_by_name("R1.2").map(ContactRef::contact),
            Some("2")
        );
        assert!(b.contact_ref_by_name("R1.1").is_none());
    }

    #[test]
    fn contacts_give_their_scope_facts() {
        use crate::scope::{ScopeContext, parse_scope, scope_holds};
        let mut lib = Library::new("lib");
        let pkg = lib.add_package("C", "").unwrap();
        lib.add_smd_inputs(
            pkg,
            &[SmdInput::new("1", p(0, 0), mil2u(40.0), mil2u(20.0))],
        )
        .unwrap();
        let mut b = Board::new("b");
        b.add_package(lib.package(pkg).unwrap().clone());
        let c = b.insert_element("C1", "", "C", false, p(0, 0)).unwrap();
        let o = b.contact_scope_facts(c, "1").unwrap();
        assert_eq!(o.object_type, 48);
        assert_eq!(o.layer, Some(1));
        assert_eq!(o.element.as_deref(), Some("C1"));
        let (hx, hy) = (mil2u(20.0), mil2u(10.0));
        assert_eq!(o.bounds, (-hx, -hy, hx, hy));
        let ctx = ScopeContext::default();
        assert!(scope_holds(&parse_scope("is_smd").unwrap(), &o, &ctx));
        assert!(!scope_holds(&parse_scope("is_pad").unwrap(), &o, &ctx));
        assert!(b.contact_scope_facts(c, "9").is_none());
        let t = scope_facts::text(21, (0, 0, 10, 10));
        assert!(scope_holds(&parse_scope("is_text").unwrap(), &t, &ctx));
        let n = scope_facts::attribute("C1", "NAME", 25, (0, 0, 10, 10));
        assert!(scope_holds(&parse_scope("is_name").unwrap(), &n, &ctx));
        assert!(!scope_holds(&parse_scope("is_value").unwrap(), &n, &ctx));
        let v = scope_facts::attribute("C1", "VALUE", 27, (0, 0, 10, 10));
        assert!(scope_holds(&parse_scope("is_value").unwrap(), &v, &ctx));
    }

    #[test]
    fn smd_lands_on_the_side_of_its_element() {
        let mut lib = Library::new("lib");
        let pkg = lib.add_package("C", "").unwrap();
        lib.add_smd_inputs(
            pkg,
            &[SmdInput::new("1", p(0, 0), mil2u(40.0), mil2u(20.0))],
        )
        .unwrap();
        let mut b = Board::new("b");
        b.add_package(lib.package(pkg).unwrap().clone());
        let c = b.insert_element("C1", "", "C", false, p(0, 0)).unwrap();
        assert!(b.contact_connects_on_layer(c, "1", 1));
        assert!(!b.contact_connects_on_layer(c, "1", 16));
        b.set_element_mirror(c, true).unwrap();
        assert!(b.contact_connects_on_layer(c, "1", 16));
    }

    #[test]
    fn airwires_join_unrouted_groups_and_vanish_when_routed() {
        let (mut b, s, r1, r2) = board();
        let aw = b.signal_air_wires(s);
        assert_eq!(aw.len(), 1);
        assert_eq!(aw[0].start_contact, Some((r1, "2".to_owned())));
        assert_eq!(aw[0].end_contact, Some((r2, "1".to_owned())));
        assert!((aw[0].length() - f64::from(mil2u(400.0))).abs() < 1.0);
        let r = b
            .route_air_wires(s, &aw, 1, mil2u(10.0), BendStyles::StraightBendStyle)
            .unwrap();
        assert_eq!(r.wires.len(), 1);
        assert_eq!(r.air_wire_count, 0);
        assert!(b.signal_air_wires(s).is_empty());
        // Routing the same airwire again skips it.
        let again = b
            .route_air_wires(s, &aw, 1, mil2u(10.0), BendStyles::StraightBendStyle)
            .unwrap();
        assert_eq!(again.skipped_air_wire_count, 1);
    }

    #[test]
    fn route_ends_are_checked() {
        let (mut b, s, _, _) = board();
        let other = b.add_signal("N2", None).unwrap();
        // R1.1 belongs to no signal.
        let e = b
            .route_path(s, &[p(-mil2u(50.0), 0), p(0, mil2u(200.0))], 1, mil2u(10.0))
            .unwrap_err();
        assert!(e.text().contains("no signal"), "{}", e.text());
        // The centre of N1's contact is not N2's.
        let e = b
            .route_path(
                other,
                &[p(mil2u(50.0), 0), p(0, mil2u(200.0))],
                1,
                mil2u(10.0),
            )
            .unwrap_err();
        assert!(e.text().contains("another signal"), "{}", e.text());
        // Width 0 with a class of width 0 fails.
        assert!(
            b.route_path(s, &[p(0, mil2u(300.0)), p(0, mil2u(400.0))], 1, 0)
                .is_err()
        );
        // A layer outside the stack fails.
        assert!(
            b.route_path(s, &[p(0, mil2u(300.0)), p(0, mil2u(400.0))], 2, 10)
                .is_err()
        );
    }

    #[test]
    fn a_route_end_inside_a_same_signal_wire_splits_it() {
        let (mut b, s, _, _) = board();
        b.route_path(s, &[p(mil2u(50.0), 0), p(mil2u(450.0), 0)], 1, mil2u(10.0))
            .unwrap();
        let r = b
            .route_path(
                s,
                &[p(mil2u(250.0), 0), p(mil2u(250.0), mil2u(200.0))],
                1,
                mil2u(10.0),
            )
            .unwrap();
        assert_eq!(r.split_wires.len(), 2);
        assert_eq!(b.copper().signal_wires(s).len(), 3);
    }

    #[test]
    fn copper_wires_carry_end_styles_into_their_outline_shape() {
        let (mut b, s, _, _) = board();
        b.route_path(s, &[p(mil2u(50.0), 0), p(mil2u(450.0), 0)], 1, mil2u(10.0))
            .unwrap();
        let w = b.copper().signal_wires(s)[0].clone();
        assert_eq!(w.cap_styles(), crate::outline::CapStyles::default());
        let mut c = w.clone();
        c.curve = -45.5;
        let shape = c.shape();
        assert_eq!(shape.curve, -45_500_000);
        assert_eq!(shape.start, (mil2u(50.0), 0));
        assert_eq!(shape.width, mil2u(10.0));
        c.set_cap_styles(crate::outline::CapStyles {
            end_cap: 0,
            join: 1,
            setting: 2,
        });
        assert_eq!(c.shape().styles.setting, 2);
    }

    #[test]
    fn route_input_places_vias_on_layer_changes() {
        let (mut b, s, _, _) = board();
        let mut ri = b
            .create_route_input(s, p(mil2u(50.0), 0), 1, mil2u(10.0))
            .unwrap();
        ri.line_to(
            p(mil2u(200.0), mil2u(100.0)),
            BendStyles::HorizontalThenVerticalBendStyle,
            0,
        )
        .unwrap();
        ri.change_layer(16, mil2u(12.0), 0).unwrap();
        ri.line_to(p(mil2u(450.0), 0), BendStyles::StraightBendStyle, 0)
            .unwrap();
        let r = b.route(s, &ri).unwrap();
        assert_eq!(r.wires.len(), 3);
        assert_eq!(r.vias.len(), 1);
        let v = &b.copper().vias()[0];
        assert_eq!((v.start_layer(), v.end_layer()), (1, 16));
        assert_eq!(r.air_wire_count, 0);
        // A failing step leaves the input unchanged.
        assert!(ri.arc_to(p(0, 0), 0.0, 0).is_err());
        assert_eq!(ri.current_point(), p(mil2u(450.0), 0));
    }

    #[test]
    fn board_objects_give_their_scope_facts() {
        use crate::scope::{ScopeContext, parse_scope, scope_holds};
        let (mut b, s, _, _) = board();
        let v = b
            .add_via_by_center_drill(s, p(0, mil2u(300.0)), mil2u(12.0), 0)
            .unwrap();
        let via = b.copper.vias().iter().find(|x| x.id() == v).unwrap();
        let sig = b.copper.signal(s).unwrap();
        let o = scope_facts::via(via, sig);
        assert_eq!(o.object_type, 54);
        assert_eq!(o.signal.as_ref().unwrap().0, sig.name());
        let r = via.diameter() / 2;
        assert_eq!(o.bounds, (-r, mil2u(300.0) - r, r, mil2u(300.0) + r));
        let ctx = ScopeContext::default();
        assert!(scope_holds(&parse_scope("is_via").unwrap(), &o, &ctx));
        assert!(!scope_holds(&parse_scope("is_pad").unwrap(), &o, &ctx));
    }

    #[test]
    fn vias_and_pours_follow_their_rules() {
        let (mut b, s, _, _) = board();
        assert!(
            b.add_via_by_center_drill(s, p(0, mil2u(300.0)), 0, 0)
                .is_err()
        );
        let v = b
            .add_via_by_center_drill(s, p(0, mil2u(300.0)), mil2u(12.0), 0)
            .unwrap();
        b.set_via_locked(v, true).unwrap();
        assert!(b.set_via_center(v, p(0, 0)).is_err());
        b.set_via_drill(v, mil2u(14.0)).unwrap();
        assert!(b.delete_via(v).is_err());
        assert!(
            b.set_via_solder_mask(v, ViaSolderMasks::OffsetViaSolderMask)
                .is_err()
        );
        let sq = [p(0, 0), p(100, 0), p(100, 100), p(0, 100)];
        assert!(b.add_pour_by_vertices(s, &sq[..2], 1, 0, 0).is_err());
        assert!(
            b.add_pour_by_vertices(s, &[p(0, 0), p(1, 0), p(0, 0)], 1, 0, 0)
                .is_err()
        );
        let pour = b.add_pour_by_vertices(s, &sq, 1, 0, 0).unwrap();
        let pp = &b.copper().pours()[0];
        assert_eq!(
            (pp.width(), pp.spacing(), pp.rank()),
            (DEFAULT_POUR_WIDTH, DEFAULT_POUR_SPACING, 1)
        );
        assert_eq!(pp.edges()[3], (p(0, 100), p(0, 0)));
        assert!(b.set_pour_rank(pour, 7).is_err());
        // A lone via's signal goes with it.
        let lone = b.add_signal("LONE", None).unwrap();
        let lv = b
            .add_via_by_center_drill(lone, p(0, mil2u(900.0)), mil2u(12.0), 0)
            .unwrap();
        b.delete_via(lv).unwrap();
        assert!(b.copper().signal(lone).is_none());
    }

    #[test]
    fn signals_follow_the_name_rules_and_delete_their_copper() {
        let (mut b, s, _, _) = board();
        assert!(b.add_signal("N1", None).is_err());
        assert!(b.add_signal("A B", None).is_err());
        assert!(b.add_signal("", None).is_err());
        let n = b.add_signal("n1", None).unwrap();
        assert!(b.set_signal_name(n, "N1").is_err());
        b.route_path(s, &[p(mil2u(50.0), 0), p(mil2u(450.0), 0)], 1, mil2u(10.0))
            .unwrap();
        assert!((b.signal_total_length(s).unwrap() - f64::from(mil2u(400.0))).abs() < 1.0);
        b.delete_signal(s).unwrap();
        assert!(b.copper().wires().is_empty());
        assert!(b.contact_ref_by_name("R1.2").is_none());
    }

    #[test]
    fn copper_width_follows_the_applying_rule_and_marks_the_outline() {
        let (mut b, s, _, _) = board();
        b.route_path(s, &[p(mil2u(50.0), 0), p(mil2u(450.0), 0)], 16, mil2u(4.0))
            .unwrap();
        b.route_path(
            s,
            &[p(mil2u(50.0), mil2u(50.0)), p(mil2u(450.0), mil2u(50.0))],
            1,
            mil2u(5.0),
        )
        .unwrap();
        let width = |b: &mut Board| -> Vec<Error> {
            b.run_drc()
                .iter()
                .filter(|e| e.code == rule::COPPER_WIDTH)
                .cloned()
                .collect()
        };
        // Both are below the built-in 6 mil; they come in the order they were made.
        let errs = width(&mut b);
        assert_eq!(errs.iter().map(|e| e.layer).collect::<Vec<_>>(), [16, 1]);
        // The marker is the wire's own outline (flags 2), so its centre is the
        // wire's middle.
        assert_eq!((errs[1].x, errs[1].y), (mil2u(250.0), mil2u(50.0)));
        // One unit of slack: a 6 mil rule passes a wire one unit narrower.
        assert_eq!(b.set_design_rule("msWidth", "5mil"), Some(true));
        let errs = width(&mut b);
        assert_eq!(errs.iter().map(|e| e.layer).collect::<Vec<_>>(), [16]);
        // A disabled rule applies to nothing.
        b.rules_mut().builtin_mut(14).unwrap().options &= !1;
        assert!(width(&mut b).is_empty());
    }

    #[test]
    fn copper_width_visits_board_wires_first_and_only_on_its_layers() {
        let (mut b, s, _, _) = board();
        b.route_path(
            s,
            &[p(0, mil2u(200.0)), p(mil2u(100.0), mil2u(200.0))],
            1,
            mil2u(4.0),
        )
        .unwrap();
        // A narrow board wire on copper comes before the signal's wire; one on
        // tPlace (21) is not taken by the rule.
        b.add_wire(
            1,
            p(0, mil2u(400.0)),
            p(mil2u(100.0), mil2u(400.0)),
            mil2u(4.0),
            0.0,
        )
        .unwrap();
        b.add_wire(
            21,
            p(0, mil2u(500.0)),
            p(mil2u(100.0), mil2u(500.0)),
            mil2u(4.0),
            0.0,
        )
        .unwrap();
        let ys: Vec<i32> = b
            .run_drc()
            .iter()
            .filter(|e| e.code == rule::COPPER_WIDTH)
            .map(|e| e.y)
            .collect();
        assert_eq!(ys, [mil2u(400.0), mil2u(200.0)]);
    }

    #[test]
    fn wire_ends_join_any_other_wire_of_the_board_on_the_layer() {
        let (mut b, s, _, _) = board();
        b.route_path(
            s,
            &[p(0, mil2u(200.0)), p(mil2u(100.0), mil2u(200.0))],
            1,
            mil2u(4.0),
        )
        .unwrap();
        let w = b.copper.wires.len() - 1;
        let (a, e) = (b.copper.wires[w].start, b.copper.wires[w].end);
        assert_eq!(b.wire_ends_joined(1, a, e, (true, w)), (false, false));
        // A board wire (no signal) ending at the far end joins it; one on another
        // layer does not.
        b.add_wire(16, e, p(mil2u(100.0), mil2u(300.0)), mil2u(4.0), 0.0)
            .unwrap();
        assert_eq!(b.wire_ends_joined(1, a, e, (true, w)), (false, false));
        b.add_wire(1, e, p(mil2u(100.0), mil2u(300.0)), mil2u(4.0), 0.0)
            .unwrap();
        assert_eq!(b.wire_ends_joined(1, a, e, (true, w)), (false, true));
    }

    #[test]
    fn a_class_width_is_a_copper_width_rule_scoped_to_the_class() {
        let (mut b, s, _, _) = board();
        let c = b.classes_mut().add("WIDE", 0, 0, 0).unwrap();
        b.set_signal_class(s, c).unwrap();
        b.route_path(
            s,
            &[p(0, mil2u(200.0)), p(mil2u(100.0), mil2u(200.0))],
            1,
            mil2u(8.0),
        )
        .unwrap();
        let fails = |b: &mut Board| {
            b.run_drc()
                .iter()
                .filter(|e| e.code == rule::COPPER_WIDTH)
                .count()
        };
        assert_eq!(fails(&mut b), 0);
        // Wider than the built-in rule: the class rule sorts ahead of it and
        // applies to the class's wires.
        assert_eq!(b.set_class_width(c, mil2u(10.0)), Ok(true));
        assert_eq!(b.class_width(c), mil2u(10.0));
        assert_eq!(b.classes().item_by_number(c).unwrap().width(), mil2u(10.0));
        let list = b.rules().rules(crate::rule::RuleKind(7));
        assert_eq!(list.len(), 2);
        assert_eq!(list[0].value, Some(mil2u(10.0)));
        assert_eq!(list[0].name, "");
        assert_eq!(list.iter().map(|r| r.priority).collect::<Vec<_>>(), [0, 1]);
        assert_eq!(fails(&mut b), 1);
        assert_eq!(b.set_class_width(c, mil2u(10.0)), Ok(false));
        // Narrower than the built-in rule: it sorts behind it, so the built-in
        // rule applies first.
        assert_eq!(b.set_class_width(c, mil2u(5.0)), Ok(true));
        assert_eq!(
            b.rules().rules(crate::rule::RuleKind(7))[1].value,
            Some(mil2u(5.0))
        );
        assert_eq!(fails(&mut b), 0);
        // 0 removes the class's rule.
        assert_eq!(b.set_class_width(c, 0), Ok(true));
        assert_eq!(b.class_width(c), 0);
        assert_eq!(b.rules().rules(crate::rule::RuleKind(7)).len(), 1);
        assert_eq!(b.set_class_width(c, 0), Ok(false));
    }

    #[test]
    fn copper_width_takes_board_texts_and_rectangles_in_creation_order() {
        use crate::primitives::TextInput;
        let mut b = Board::new("b");
        // A 4 mil wide rectangle on copper, then a vector text of stroke 8 % of
        // 50 mil = 4 mil, then a proportional text that the rule only takes in
        // the vector font.
        b.edit_objects(|d, l| {
            d.add_rectangle(l, p(0, 0), p(mil2u(4.0), mil2u(100.0)), 1, 0.0)
                .unwrap();
            let mut t = TextInput::new("V", p(mil2u(200.0), 0), mil2u(50.0), 1);
            t.ratio = 8;
            t.font = crate::enums::Fonts::VectorFont;
            d.add_text_input(l, &t).unwrap();
            let mut t = TextInput::new("P", p(mil2u(400.0), 0), mil2u(50.0), 1);
            t.ratio = 8;
            t.font = crate::enums::Fonts::ProportionalFont;
            d.add_text_input(l, &t).unwrap();
            // Off the copper layers: not taken.
            d.add_rectangle(l, p(0, 0), p(mil2u(4.0), mil2u(100.0)), 21, 0.0)
                .unwrap();
        });
        let xs = |b: &mut Board| -> Vec<i32> {
            b.run_drc()
                .iter()
                .filter(|e| e.code == rule::COPPER_WIDTH)
                .map(|e| e.x)
                .collect()
        };
        assert_eq!(xs(&mut b), [mil2u(2.0), mil2u(200.0)]);
        // alwaysvectorfont measures the proportional text by its stroke too.
        b.set_always_vector_font(true);
        assert_eq!(xs(&mut b), [mil2u(2.0), mil2u(200.0), mil2u(400.0)]);
    }

    #[test]
    fn copper_width_measures_smds_by_their_shorter_side() {
        let mut lib = Library::new("L");
        let pkg = lib.add_package("THIN", "").unwrap();
        lib.add_smd_inputs(pkg, &[SmdInput::new("1", p(0, 0), mil2u(20.0), mil2u(4.0))])
            .unwrap();
        let mut b = Board::new("b");
        b.add_package(lib.package(pkg).unwrap().clone());
        b.insert_element("U1", "", "THIN", false, p(mil2u(100.0), mil2u(100.0)))
            .unwrap();
        let errs: Vec<Error> = b
            .run_drc()
            .iter()
            .filter(|e| e.code == rule::COPPER_WIDTH)
            .cloned()
            .collect();
        assert_eq!(errs.len(), 1);
        assert_eq!((errs[0].x, errs[0].y), (mil2u(100.0), mil2u(100.0)));
        assert_eq!(errs[0].layer, 1);
    }

    #[test]
    fn drc_reports_width_drill_clearance_overlap_and_airwires() {
        let (mut b, s, _, _) = board();
        // An airwire, nothing else.
        let errs = b.run_drc().to_vec();
        assert_eq!(
            errs.iter().map(|e| e.code).collect::<Vec<_>>(),
            [rule::AIR_WIRE]
        );
        assert_eq!(errs[0].error_type, ErrorTypes::AirwireErrorType);
        assert!(b.checked());
        // A 4 mil wire is narrower than 6 mil.
        b.route_path(s, &[p(mil2u(50.0), 0), p(mil2u(450.0), 0)], 1, mil2u(4.0))
            .unwrap();
        let codes: Vec<i32> = b.run_drc().iter().map(|e| e.code).collect();
        assert_eq!(codes, [rule::COPPER_WIDTH]);
        // A wire of another signal 3 mil from N1's wire edge: clearance; touching it:
        // overlap.
        let o = b.add_signal("N2", None).unwrap();
        let y = mil2u(2.0) + mil2u(3.0) + mil2u(3.0);
        b.route_path(o, &[p(mil2u(100.0), y), p(mil2u(200.0), y)], 1, mil2u(6.0))
            .unwrap();
        let codes: Vec<i32> = b.run_drc().iter().map(|e| e.code).collect();
        assert!(codes.contains(&rule::COPPER_CLEARANCE), "{codes:?}");
        b.route_path(
            o,
            &[p(mil2u(300.0), mil2u(4.0)), p(mil2u(300.0), mil2u(100.0))],
            1,
            mil2u(6.0),
        )
        .unwrap();
        let errs = b.run_drc().to_vec();
        assert!(errs.iter().any(|e| e.code == rule::OVERLAP));
        // Ids run 0.. in order, signatures are stable across runs.
        assert!(errs.iter().enumerate().all(|(i, e)| e.id == i));
        // maxErrors limits nothing.
        assert!(errs.len() > 1);
        b.design_rules_mut().set("maxErrors", "1");
        assert_eq!(b.run_drc().len(), errs.len());
        let again = b.run_drc().to_vec();
        assert_eq!(
            errs.iter().map(|e| &e.signature).collect::<Vec<_>>(),
            again.iter().map(|e| &e.signature).collect::<Vec<_>>()
        );
        // A 10 mil via drill is below 0.35 mm.
        b.add_via_by_center_drill(s, p(mil2u(450.0), mil2u(300.0)), mil2u(10.0), 0)
            .unwrap();
        assert!(b.run_drc().iter().any(|e| e.code == rule::DRILL_SIZE));
    }

    #[test]
    fn drc_checks_the_outline_clearance() {
        let (mut b, s, _, _) = board();
        b.add_wire(
            DIMENSION_LAYER,
            p(-mil2u(100.0), -mil2u(80.0)),
            p(mil2u(600.0), -mil2u(80.0)),
            0,
            0.0,
        )
        .unwrap();
        b.route_path(s, &[p(mil2u(50.0), 0), p(mil2u(450.0), 0)], 1, mil2u(10.0))
            .unwrap();
        // Pads reach 30 mil below 0, leaving 50 mil to the outline: fine at 40 mil.
        assert!(
            !b.run_drc()
                .iter()
                .any(|e| e.code == rule::BOARD_OUTLINE_CLEARANCE)
        );
        b.design_rules_mut().set("mdCopperDimension", "60mil");
        assert!(
            b.run_drc()
                .iter()
                .any(|e| e.code == rule::BOARD_OUTLINE_CLEARANCE)
        );
        b.design_rules_mut().set("mdCopperDimension", "0mil");
        assert!(
            !b.run_drc()
                .iter()
                .any(|e| e.code == rule::BOARD_OUTLINE_CLEARANCE)
        );
    }
}
