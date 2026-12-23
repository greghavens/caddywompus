//! Drawing primitives (§13): wires, circles, rectangles, holes, texts, filled
//! shapes and cutouts, splines and dimensions, plus the `Arc` and `Area` value
//! objects.
//!
//! One [`Drawing`] holds the primitives of one container: a board, a sheet, a
//! library package or a library symbol. Creators create exactly what they are
//! given: nothing is merged, routed or connected. The layer rules of §2.6 apply to
//! every creator and layer setter; a drawing inside a library embedded in a board
//! or schematic is read-only.

use crate::enums::{Caps, DimensionTypes, Fonts, GridUnits, TextAlignments, WireStyles};
use crate::error::EcadError;
use crate::frame::{FrameContainer, MAX_LAYER_NUMBER};
use crate::ids::{
    CircleId, DimensionId, HoleId, PolyCutoutId, PolyShapeId, RectangleId, SplineId, TextId, WireId,
};
use crate::layers::Layers;
use crate::units::{
    COORD_LIMIT_U, EcadPoint2D, MM_013_U, RADIUS_LIMIT_U, SEVENTY_MIL_U, SIX_MIL_U, WIDTH_LIMIT_U,
    is_free_angle, is_schematic_angle, quantise_text_angle, read_back_angle_01,
};

/// Layer 17 Pads.
pub const LAYER_PADS: usize = 17;
/// Layer 18 Vias.
pub const LAYER_VIAS: usize = 18;
/// Layer 19 Unrouted.
pub const LAYER_UNROUTED: usize = 19;
/// Layer 20 Dimension (the board outline).
pub const LAYER_DIMENSION: usize = 20;
/// Layer 23 tOrigins.
pub const LAYER_T_ORIGINS: usize = 23;
/// Layer 24 bOrigins.
pub const LAYER_B_ORIGINS: usize = 24;
/// Layer 41 tRestrict.
pub const LAYER_T_RESTRICT: usize = 41;
/// Layer 42 bRestrict.
pub const LAYER_B_RESTRICT: usize = 42;
/// Layer 43 vRestrict.
pub const LAYER_V_RESTRICT: usize = 43;
/// Layer 45 Holes.
pub const LAYER_HOLES: usize = 45;
/// Layer 46 Milling.
pub const LAYER_MILLING: usize = 46;
/// Layer 91 Nets.
pub const LAYER_NETS: usize = 91;
/// Layer 92 Busses.
pub const LAYER_BUSSES: usize = 92;

/// What kind of object a layer is checked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LayerUse {
    Wire,
    Circle,
    Rectangle,
    Text,
    Shape,
    Dimension,
}

/// True for the copper layers 1..=16.
#[must_use]
pub fn is_copper_layer(layer: usize) -> bool {
    (1..=16).contains(&layer)
}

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

/// A wire of a drawing (§13.1).
#[derive(Clone, Debug, PartialEq)]
pub struct DrawWire {
    pub(crate) id: WireId,
    pub(crate) start: EcadPoint2D,
    pub(crate) end: EcadPoint2D,
    pub(crate) layer: usize,
    pub(crate) width: i32,
    pub(crate) style: WireStyles,
    pub(crate) curve: f64,
    pub(crate) locked: bool,
    pub(crate) cap_styles: crate::outline::CapStyles,
}

/// The arc of a curved wire (§13.10).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc {
    /// Start angle, 0.0–359.9.
    pub angle1: f64,
    /// End angle, 0.0–719.9 (always above `angle1`).
    pub angle2: f64,
    /// First end (the end the arc starts from counterclockwise).
    pub x1: i32,
    /// First end Y.
    pub y1: i32,
    /// Second end X.
    pub x2: i32,
    /// Second end Y.
    pub y2: i32,
    /// Centre X.
    pub xc: i32,
    /// Centre Y.
    pub yc: i32,
    /// Layer.
    pub layer: usize,
    /// Radius.
    pub radius: i32,
    /// Line width.
    pub width: i32,
    /// Cap style.
    pub cap: Caps,
}

/// An axis-aligned area (§13.10): lower-left and upper-right corners.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Area {
    /// Lower-left X.
    pub x1: i32,
    /// Lower-left Y.
    pub y1: i32,
    /// Upper-right X.
    pub x2: i32,
    /// Upper-right Y.
    pub y2: i32,
}

/// The centre and radius of the arc from `a` to `b` bulging by `curve` degrees
/// (positive = counterclockwise), as floating point.
fn arc_geometry(a: EcadPoint2D, b: EcadPoint2D, curve: f64) -> (f64, f64, f64) {
    let (ax, ay) = (f64::from(a.x()), f64::from(a.y()));
    let (bx, by) = (f64::from(b.x()), f64::from(b.y()));
    let (dx, dy) = (bx - ax, by - ay);
    let chord = dx.hypot(dy);
    let half = curve.to_radians() / 2.0;
    let radius = chord / 2.0 / half.sin().abs();
    // Distance from the chord midpoint to the centre, towards the left of a→b for a
    // counterclockwise arc.
    let d = chord / 2.0 / half.tan();
    let (mx, my) = ((ax + bx) / 2.0, (ay + by) / 2.0);
    let (nx, ny) = (-dy / chord, dx / chord);
    (mx + nx * d, my + ny * d, radius)
}

impl DrawWire {
    /// End styles for the outline (round end and join, automatic caps for a new
    /// wire). The end style is the wire's [`DrawWire::cap`].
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
    /// Id.
    #[must_use]
    pub fn id(&self) -> WireId {
        self.id
    }
    /// Start point.
    #[must_use]
    pub fn start_point(&self) -> EcadPoint2D {
        self.start
    }
    /// End point.
    #[must_use]
    pub fn end_point(&self) -> EcadPoint2D {
        self.end
    }
    /// Layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
    /// Width.
    #[must_use]
    pub fn width(&self) -> i32 {
        self.width
    }
    /// Cap style: the end style of its outline.
    #[must_use]
    pub fn cap(&self) -> Caps {
        Caps::from_i32(self.cap_styles.end_cap).unwrap_or(Caps::RoundCap)
    }
    /// Line style.
    #[must_use]
    pub fn style(&self) -> WireStyles {
        self.style
    }
    /// Curve in degrees (0 = straight).
    #[must_use]
    pub fn curve(&self) -> f64 {
        self.curve
    }
    /// Lock flag.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }

    /// The length: the chord when straight, else the arc length.
    #[must_use]
    pub fn length(&self) -> f64 {
        if self.curve == 0.0 {
            let dx = f64::from(self.end.x()) - f64::from(self.start.x());
            let dy = f64::from(self.end.y()) - f64::from(self.start.y());
            return dx.hypot(dy);
        }
        let (_, _, r) = arc_geometry(self.start, self.end, self.curve);
        r * self.curve.to_radians().abs()
    }

    /// The arc of a curved wire; `None` when straight. The arc runs
    /// counterclockwise from (x1, y1) to (x2, y2), so a clockwise wire has its ends
    /// swapped.
    #[must_use]
    pub fn arc(&self) -> Option<Arc> {
        if self.curve == 0.0 {
            return None;
        }
        let (cx, cy, r) = arc_geometry(self.start, self.end, self.curve);
        let (from, to) = if self.curve > 0.0 {
            (self.start, self.end)
        } else {
            (self.end, self.start)
        };
        let ang = |p: EcadPoint2D| {
            (f64::from(p.y()) - cy)
                .atan2(f64::from(p.x()) - cx)
                .to_degrees()
                .rem_euclid(360.0)
        };
        let a1 = read_back_angle_01(ang(from)).rem_euclid(360.0);
        let a2 = read_back_angle_01(a1 + self.curve.abs());
        let round = |v: f64| v.round() as i32;
        Some(Arc {
            angle1: a1,
            angle2: a2,
            x1: from.x(),
            y1: from.y(),
            x2: to.x(),
            y2: to.y(),
            xc: round(cx),
            yc: round(cy),
            layer: self.layer,
            radius: round(r),
            width: self.width,
            cap: self.cap(),
        })
    }
}

/// A circle (§13.2).
#[derive(Clone, Debug, PartialEq)]
pub struct Circle {
    pub(crate) id: CircleId,
    pub(crate) center: EcadPoint2D,
    pub(crate) radius: i32,
    pub(crate) width: i32,
    pub(crate) layer: usize,
    pub(crate) locked: bool,
}

impl Circle {
    /// Id.
    #[must_use]
    pub fn id(&self) -> CircleId {
        self.id
    }
    /// Centre.
    #[must_use]
    pub fn center(&self) -> EcadPoint2D {
        self.center
    }
    /// Radius.
    #[must_use]
    pub fn radius(&self) -> i32 {
        self.radius
    }
    /// Diameter (twice the radius).
    #[must_use]
    pub fn diameter(&self) -> i64 {
        2 * i64::from(self.radius)
    }
    /// Line width; 0 = filled disc.
    #[must_use]
    pub fn width(&self) -> i32 {
        self.width
    }
    /// Layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
}

/// A filled rectangle (§13.3), stored normalised.
#[derive(Clone, Debug, PartialEq)]
pub struct Rectangle {
    pub(crate) id: RectangleId,
    pub(crate) x1: i32,
    pub(crate) y1: i32,
    pub(crate) x2: i32,
    pub(crate) y2: i32,
    pub(crate) angle: f64,
    pub(crate) layer: usize,
    pub(crate) locked: bool,
}

impl Rectangle {
    /// Id.
    #[must_use]
    pub fn id(&self) -> RectangleId {
        self.id
    }
    /// Lower-left corner.
    #[must_use]
    pub fn lower_left(&self) -> EcadPoint2D {
        EcadPoint2D::create(self.x1, self.y1)
    }
    /// Upper-right corner.
    #[must_use]
    pub fn upper_right(&self) -> EcadPoint2D {
        EcadPoint2D::create(self.x2, self.y2)
    }
    /// Centre.
    #[must_use]
    pub fn center(&self) -> EcadPoint2D {
        let mid = |a: i32, b: i32| ((i64::from(a) + i64::from(b)) / 2) as i32;
        EcadPoint2D::create(mid(self.x1, self.x2), mid(self.y1, self.y2))
    }
    /// Width before rotation.
    #[must_use]
    pub fn width(&self) -> i64 {
        i64::from(self.x2) - i64::from(self.x1)
    }
    /// Height before rotation.
    #[must_use]
    pub fn height(&self) -> i64 {
        i64::from(self.y2) - i64::from(self.y1)
    }
    /// Rotation angle.
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }
    /// Layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
}

/// A non-plated hole on layer 45 (§13.5).
#[derive(Clone, Debug, PartialEq)]
pub struct Hole {
    pub(crate) id: HoleId,
    pub(crate) center: EcadPoint2D,
    pub(crate) drill: i32,
    pub(crate) locked: bool,
}

impl Hole {
    /// Id.
    #[must_use]
    pub fn id(&self) -> HoleId {
        self.id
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
    /// The same as the drill.
    #[must_use]
    pub fn diameter(&self) -> i32 {
        self.drill
    }
    /// Lock flag.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }
}

/// The settings of a text to create (§13.6 `TextInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct TextInput {
    /// Text; `\n` breaks lines, a leading `>` makes it a placeholder.
    pub value: String,
    /// Anchor position.
    pub position: EcadPoint2D,
    /// Size (1..64 000 000).
    pub size: i32,
    /// Layer.
    pub layer: usize,
    /// Angle (default 0).
    pub angle: f64,
    /// Alignment (default bottom left).
    pub align: TextAlignments,
    /// Font (default proportional).
    pub font: Fonts,
    /// Stroke ratio in percent of the size (0..31, default 8).
    pub ratio: i32,
    /// Line distance in percent (0..250, default 50).
    pub line_distance: i32,
    /// Mirror (default false).
    pub mirror: bool,
    /// Spin (default false).
    pub spin: bool,
}

impl TextInput {
    /// `Texts.createInput(value, position, size, layer)` with the defaults.
    #[must_use]
    pub fn new(value: &str, position: EcadPoint2D, size: i32, layer: usize) -> Self {
        Self {
            value: value.to_owned(),
            position,
            size,
            layer,
            angle: 0.0,
            align: TextAlignments::BottomLeftTextAlignment,
            font: Fonts::ProportionalFont,
            ratio: 8,
            line_distance: 50,
            mirror: false,
            spin: false,
        }
    }
}

/// A text (§13.6).
#[derive(Clone, Debug, PartialEq)]
pub struct Text {
    pub(crate) id: TextId,
    pub(crate) value: String,
    pub(crate) position: EcadPoint2D,
    pub(crate) size: i32,
    pub(crate) layer: usize,
    pub(crate) angle: f64,
    pub(crate) align: TextAlignments,
    pub(crate) font: Fonts,
    pub(crate) ratio: i32,
    pub(crate) line_distance: i32,
    pub(crate) mirror: bool,
    pub(crate) spin: bool,
    pub(crate) locked: bool,
}

impl Text {
    /// Id.
    #[must_use]
    pub fn id(&self) -> TextId {
        self.id
    }
    /// Text.
    #[must_use]
    pub fn value(&self) -> &str {
        &self.value
    }
    /// Anchor position.
    #[must_use]
    pub fn position(&self) -> EcadPoint2D {
        self.position
    }
    /// Size.
    #[must_use]
    pub fn size(&self) -> i32 {
        self.size
    }
    /// Layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
    /// Angle, read back to 0.1 degree.
    #[must_use]
    pub fn angle(&self) -> f64 {
        read_back_angle_01(self.angle)
    }
    /// Alignment.
    #[must_use]
    pub fn align(&self) -> TextAlignments {
        self.align
    }
    /// Font.
    #[must_use]
    pub fn font(&self) -> Fonts {
        self.font
    }
    /// Stroke ratio.
    #[must_use]
    pub fn ratio(&self) -> i32 {
        self.ratio
    }
    /// Line distance in percent.
    #[must_use]
    pub fn line_distance(&self) -> i32 {
        self.line_distance
    }
    /// Mirror flag.
    #[must_use]
    pub fn mirror(&self) -> bool {
        self.mirror
    }
    /// Spin flag.
    #[must_use]
    pub fn spin(&self) -> bool {
        self.spin
    }
    /// The pitch between lines: size × (100 + line distance) / 100.
    #[must_use]
    pub fn line_pitch(&self) -> i64 {
        i64::from(self.size) * (100 + i64::from(self.line_distance)) / 100
    }
}

/// A filled polygon (§13.7): vertices with the curve of each edge (edge `i` runs
/// from vertex `i` to vertex `i + 1`, the last edge closes).
#[derive(Clone, Debug, PartialEq)]
pub struct PolyShape {
    pub(crate) id: PolyShapeId,
    pub(crate) vertices: Vec<EcadPoint2D>,
    pub(crate) curves: Vec<f64>,
    pub(crate) layer: usize,
    pub(crate) edge_ids: Vec<WireId>,
    pub(crate) locked: bool,
}

impl PolyShape {
    /// Id.
    #[must_use]
    pub fn id(&self) -> PolyShapeId {
        self.id
    }
    /// Layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
    /// Vertices.
    #[must_use]
    pub fn vertices(&self) -> &[EcadPoint2D] {
        &self.vertices
    }
    /// The edges as wires (width 0, continuous).
    #[must_use]
    pub fn wires(&self) -> Vec<DrawWire> {
        edges_of(&self.vertices, &self.curves, self.layer, &self.edge_ids)
    }
}

/// A polygon cutout (§13.7): read from files, never created through the API.
#[derive(Clone, Debug, PartialEq)]
pub struct PolyCutout {
    pub(crate) id: PolyCutoutId,
    pub(crate) vertices: Vec<EcadPoint2D>,
    pub(crate) curves: Vec<f64>,
    pub(crate) layer: usize,
    pub(crate) edge_ids: Vec<WireId>,
}

impl PolyCutout {
    /// Id.
    #[must_use]
    pub fn id(&self) -> PolyCutoutId {
        self.id
    }
    /// Layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
    /// The edges as wires.
    #[must_use]
    pub fn wires(&self) -> Vec<DrawWire> {
        edges_of(&self.vertices, &self.curves, self.layer, &self.edge_ids)
    }
}

fn edges_of(
    vertices: &[EcadPoint2D],
    curves: &[f64],
    layer: usize,
    ids: &[WireId],
) -> Vec<DrawWire> {
    let n = vertices.len();
    (0..n)
        .map(|i| DrawWire {
            id: ids[i],
            start: vertices[i],
            end: vertices[(i + 1) % n],
            layer,
            width: 0,
            style: WireStyles::ContinuousWireStyle,
            curve: curves.get(i).copied().unwrap_or(0.0),
            locked: false,
            cap_styles: crate::outline::CapStyles::default(),
        })
        .collect()
}

/// A spline (§13.8): read from files (board shapes); no creator.
#[derive(Clone, Debug, PartialEq)]
pub struct Spline {
    pub(crate) id: SplineId,
    pub(crate) control_points: Vec<EcadPoint2D>,
    pub(crate) layer: usize,
    pub(crate) width: i32,
    pub(crate) locked: bool,
}

impl Spline {
    /// Id.
    #[must_use]
    pub fn id(&self) -> SplineId {
        self.id
    }
    /// Layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
    /// Width.
    #[must_use]
    pub fn width(&self) -> i32 {
        self.width
    }
    /// Lock flag.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }
    /// Control points.
    #[must_use]
    pub fn control_points(&self) -> &[EcadPoint2D] {
        &self.control_points
    }
}

/// A dimension (§13.9).
#[derive(Clone, Debug, PartialEq)]
pub struct Dimension {
    pub(crate) id: DimensionId,
    pub(crate) kind: DimensionTypes,
    pub(crate) p1: EcadPoint2D,
    pub(crate) p2: EcadPoint2D,
    pub(crate) p3: EcadPoint2D,
    pub(crate) layer: usize,
    pub(crate) size: i32,
    pub(crate) ratio: i32,
    pub(crate) width: i32,
    pub(crate) unit: GridUnits,
    pub(crate) precision: i32,
    pub(crate) unit_visible: bool,
    pub(crate) extension_width: i32,
    pub(crate) extension_length: i32,
    pub(crate) extension_offset: i32,
    pub(crate) locked: bool,
}

impl Dimension {
    /// Id.
    #[must_use]
    pub fn id(&self) -> DimensionId {
        self.id
    }
    /// Kind.
    #[must_use]
    pub fn dimension_type(&self) -> DimensionTypes {
        self.kind
    }
    /// First point.
    #[must_use]
    pub fn point1(&self) -> EcadPoint2D {
        self.p1
    }
    /// Second point.
    #[must_use]
    pub fn point2(&self) -> EcadPoint2D {
        self.p2
    }
    /// Third point.
    #[must_use]
    pub fn point3(&self) -> EcadPoint2D {
        self.p3
    }
    /// Layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }
    /// Text size.
    #[must_use]
    pub fn size(&self) -> i32 {
        self.size
    }
    /// Text ratio.
    #[must_use]
    pub fn ratio(&self) -> i32 {
        self.ratio
    }
    /// Line width; arrows are 20 × width long.
    #[must_use]
    pub fn width(&self) -> i32 {
        self.width
    }
    /// Unit.
    #[must_use]
    pub fn unit(&self) -> GridUnits {
        self.unit
    }
    /// Precision (angles always one decimal).
    #[must_use]
    pub fn precision(&self) -> i32 {
        self.precision
    }
    /// Whether the unit is shown.
    #[must_use]
    pub fn unit_visible(&self) -> bool {
        self.unit_visible
    }
    /// Extension line width (0 = the line width).
    #[must_use]
    pub fn extension_width(&self) -> i32 {
        self.extension_width
    }
    /// Extension line length (0 = 15 × extension width).
    #[must_use]
    pub fn extension_length(&self) -> i32 {
        self.extension_length
    }
    /// Extension line offset.
    #[must_use]
    pub fn extension_offset(&self) -> i32 {
        self.extension_offset
    }

    /// The extension width in effect.
    #[must_use]
    pub fn effective_extension_width(&self) -> i32 {
        if self.extension_width == 0 {
            self.width
        } else {
            self.extension_width
        }
    }

    /// The extension length in effect.
    #[must_use]
    pub fn effective_extension_length(&self) -> i64 {
        if self.extension_length == 0 {
            15 * i64::from(self.effective_extension_width())
        } else {
            i64::from(self.extension_length)
        }
    }

    /// The arrow length: 20 × width.
    #[must_use]
    pub fn arrow_length(&self) -> i64 {
        20 * i64::from(self.width)
    }

    /// The measured value: a distance in internal units, or an angle in degrees
    /// rounded to one decimal; `None` for a leader.
    #[must_use]
    pub fn value(&self) -> Option<f64> {
        let d = |a: EcadPoint2D, b: EcadPoint2D| {
            (f64::from(b.x()) - f64::from(a.x())).hypot(f64::from(b.y()) - f64::from(a.y()))
        };
        match self.kind {
            DimensionTypes::ParallelDimensionType | DimensionTypes::DiameterDimensionType => {
                Some(d(self.p1, self.p2))
            }
            DimensionTypes::HorizontalDimensionType => {
                Some((f64::from(self.p2.x()) - f64::from(self.p1.x())).abs())
            }
            DimensionTypes::VerticalDimensionType => {
                Some((f64::from(self.p2.y()) - f64::from(self.p1.y())).abs())
            }
            DimensionTypes::RadiusDimensionType => Some(d(self.p1, self.p2)),
            DimensionTypes::AngleDimensionType => Some(ccw_angle(self.p1, self.p2, self.p3)),
            DimensionTypes::LeaderDimensionType => None,
        }
    }
}

/// The counterclockwise angle from leg (vertex→a) to leg (vertex→b), 0 ≤ v < 360,
/// rounded to one decimal.
fn ccw_angle(vertex: EcadPoint2D, a: EcadPoint2D, b: EcadPoint2D) -> f64 {
    let ang = |p: EcadPoint2D| {
        (f64::from(p.y()) - f64::from(vertex.y())).atan2(f64::from(p.x()) - f64::from(vertex.x()))
    };
    let v = (ang(b) - ang(a)).to_degrees().rem_euclid(360.0);
    let v = (v * 10.0).round() / 10.0;
    if v >= 360.0 { 0.0 } else { v }
}

fn rp(x: f64, y: f64) -> EcadPoint2D {
    let c = |v: f64| v.round().clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i32;
    EcadPoint2D::create(c(x), c(y))
}

/// Re-adjusts the dependent point of a dimension the way creation places it;
/// fails when a measured distance or leg becomes zero.
fn adjust_dimension(
    kind: DimensionTypes,
    p1: EcadPoint2D,
    p2: EcadPoint2D,
    p3: EcadPoint2D,
    width: i32,
) -> Result<(EcadPoint2D, EcadPoint2D, EcadPoint2D), EcadError> {
    let f = |p: EcadPoint2D| (f64::from(p.x()), f64::from(p.y()));
    let (x1, y1) = f(p1);
    let (x2, y2) = f(p2);
    let (x3, y3) = f(p3);
    match kind {
        DimensionTypes::ParallelDimensionType => {
            if p1 == p2 {
                return Err(caller("the measured points must differ"));
            }
            let (dx, dy) = (x2 - x1, y2 - y1);
            let len = dx.hypot(dy);
            let (nx, ny) = (-dy / len, dx / len);
            let off = (x3 - x1) * nx + (y3 - y1) * ny;
            Ok((
                p1,
                p2,
                rp((x1 + x2) / 2.0 + nx * off, (y1 + y2) / 2.0 + ny * off),
            ))
        }
        DimensionTypes::HorizontalDimensionType => {
            if p1.x() == p2.x() {
                return Err(caller("a horizontal dimension needs different X values"));
            }
            Ok((p1, p2, rp((x1 + x2) / 2.0, y3)))
        }
        DimensionTypes::VerticalDimensionType => {
            if p1.y() == p2.y() {
                return Err(caller("a vertical dimension needs different Y values"));
            }
            Ok((p1, p2, rp(x3, (y1 + y2) / 2.0)))
        }
        DimensionTypes::DiameterDimensionType => {
            if p1 == p2 {
                return Err(caller("the measured points must differ"));
            }
            let (dx, dy) = (x2 - x1, y2 - y1);
            let cross = dx * (y3 - y1) - dy * (x3 - x1);
            if cross == 0.0 {
                return Ok((p1, p2, p2));
            }
            let len = dx.hypot(dy);
            let (nx, ny) = (-dy / len, dx / len);
            let off = (x3 - x1) * nx + (y3 - y1) * ny;
            Ok((
                p1,
                p2,
                rp((x1 + x2) / 2.0 + nx * off, (y1 + y2) / 2.0 + ny * off),
            ))
        }
        DimensionTypes::RadiusDimensionType => {
            if p1 == p2 {
                return Err(caller(
                    "the point on the circle must differ from the centre",
                ));
            }
            let (dx, dy) = (x2 - x1, y2 - y1);
            let r = dx.hypot(dy);
            let (ux, uy) = (dx / r, dy / r);
            let along = (x3 - x1) * ux + (y3 - y1) * uy;
            let perp = (x3 - x1) * -uy + (y3 - y1) * ux;
            let beyond = 3.0 * 20.0 * f64::from(width);
            let t = along.clamp(0.0, r + beyond);
            Ok((p1, p2, rp(x1 + ux * t - uy * perp, y1 + uy * t + ux * perp)))
        }
        DimensionTypes::AngleDimensionType => {
            if p2 == p1 || p3 == p1 {
                return Err(caller("the legs of an angle must not have zero length"));
            }
            let (dx, dy) = (x2 - x1, y2 - y1);
            let l = dx.hypot(dy);
            let r = (x3 - x1).hypot(y3 - y1);
            Ok((p1, rp(x1 + dx / l * r, y1 + dy / l * r), p3))
        }
        DimensionTypes::LeaderDimensionType => {
            if p1 == p2 {
                return Err(caller("the bend must differ from the arrow tip"));
            }
            Ok((p1, p2, p3))
        }
    }
}

/// One container's drawing primitives.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawing {
    pub(crate) container: FrameContainer,
    /// A library embedded in a board or schematic: read-only.
    pub(crate) embedded: bool,
    /// The board outline is locked (derived from the 3D design).
    pub(crate) outline_locked: bool,
    pub(crate) wires: Vec<DrawWire>,
    pub(crate) circles: Vec<Circle>,
    pub(crate) rectangles: Vec<Rectangle>,
    pub(crate) holes: Vec<Hole>,
    pub(crate) texts: Vec<Text>,
    pub(crate) shapes: Vec<PolyShape>,
    pub(crate) cutouts: Vec<PolyCutout>,
    pub(crate) splines: Vec<Spline>,
    pub(crate) dimensions: Vec<Dimension>,
}

impl Drawing {
    /// An empty drawing of `container`.
    #[must_use]
    pub fn new(container: FrameContainer) -> Self {
        Self {
            container,
            embedded: false,
            outline_locked: false,
            wires: Vec::new(),
            circles: Vec::new(),
            rectangles: Vec::new(),
            holes: Vec::new(),
            texts: Vec::new(),
            shapes: Vec::new(),
            cutouts: Vec::new(),
            splines: Vec::new(),
            dimensions: Vec::new(),
        }
    }

    /// The container kind.
    #[must_use]
    pub fn container(&self) -> FrameContainer {
        self.container
    }

    /// Marks the drawing as part of an embedded (read-only) library.
    pub fn set_embedded(&mut self, embedded: bool) {
        self.embedded = embedded;
    }

    /// Sets whether the board outline is locked.
    pub fn set_outline_locked(&mut self, locked: bool) {
        self.outline_locked = locked;
    }

    /// Wires.
    #[must_use]
    pub fn wires(&self) -> &[DrawWire] {
        &self.wires
    }
    /// Circles.
    #[must_use]
    pub fn circles(&self) -> &[Circle] {
        &self.circles
    }
    /// Rectangles.
    #[must_use]
    pub fn rectangles(&self) -> &[Rectangle] {
        &self.rectangles
    }
    /// Holes.
    #[must_use]
    pub fn holes(&self) -> &[Hole] {
        &self.holes
    }
    /// Texts.
    #[must_use]
    pub fn texts(&self) -> &[Text] {
        &self.texts
    }
    /// Filled polygon shapes.
    #[must_use]
    pub fn poly_shapes(&self) -> &[PolyShape] {
        &self.shapes
    }
    /// Polygon cutouts.
    #[must_use]
    pub fn poly_cutouts(&self) -> &[PolyCutout] {
        &self.cutouts
    }
    /// Splines.
    #[must_use]
    pub fn splines(&self) -> &[Spline] {
        &self.splines
    }
    /// Dimensions.
    #[must_use]
    pub fn dimensions(&self) -> &[Dimension] {
        &self.dimensions
    }

    fn writable(&self) -> Result<(), EcadError> {
        if self.embedded {
            Err(caller(
                "a library embedded in a design is read-only; edit the library instead",
            ))
        } else {
            Ok(())
        }
    }

    /// The §2.6 layer rules for creating `what` on `layer`.
    fn check_layer(&self, layers: &Layers, layer: usize, what: LayerUse) -> Result<(), EcadError> {
        if !(1..=MAX_LAYER_NUMBER).contains(&layer) {
            return Err(caller(format!(
                "the layer {layer} is outside 1..{MAX_LAYER_NUMBER}"
            )));
        }
        if layers.item_by_number(layer).is_none() {
            return Err(caller(format!("layer {layer} is not defined")));
        }
        let never = [
            LAYER_PADS,
            LAYER_VIAS,
            LAYER_UNROUTED,
            LAYER_T_ORIGINS,
            LAYER_B_ORIGINS,
        ];
        let restrict = (LAYER_T_RESTRICT..=LAYER_V_RESTRICT).contains(&layer);
        let refused = never.contains(&layer)
            || (self.container == FrameContainer::Package && (88..=99).contains(&layer))
            || (self.container == FrameContainer::Symbol && (1..=80).contains(&layer))
            || (what == LayerUse::Dimension && restrict)
            || (matches!(what, LayerUse::Text | LayerUse::Circle) && layer == LAYER_B_RESTRICT)
            || (what == LayerUse::Wire
                && self.container == FrameContainer::Board
                && is_copper_layer(layer))
            || (what == LayerUse::Wire
                && self.container == FrameContainer::Sheet
                && (layer == LAYER_NETS || layer == LAYER_BUSSES))
            || (what == LayerUse::Circle
                && self.outline_locked
                && (layer == LAYER_DIMENSION || layer == LAYER_MILLING));
        if refused {
            return Err(caller(format!(
                "this object cannot be placed on layer {layer}"
            )));
        }
        if layers.is_locked(layer) {
            return Err(caller(format!("layer {layer} is locked")));
        }
        Ok(())
    }

    /// The rules for moving an object from `from` to `to`: the creation rules, and
    /// an object on 41–43 cannot leave them (re-assigning the same layer succeeds).
    fn check_relayer(
        &self,
        layers: &Layers,
        from: usize,
        to: usize,
        what: LayerUse,
    ) -> Result<(), EcadError> {
        if from == to {
            return Ok(());
        }
        if (LAYER_T_RESTRICT..=LAYER_V_RESTRICT).contains(&from) {
            return Err(caller("an object on a restrict layer must stay there"));
        }
        self.check_layer(layers, to, what)
    }

    fn check_editable(&self, layers: &Layers, locked: bool, layer: usize) -> Result<(), EcadError> {
        self.writable()?;
        if locked || layers.is_locked(layer) {
            return Err(caller("the object is locked"));
        }
        Ok(())
    }

    /// Whether an object is editable: not locked, layer not locked, not part of a
    /// locked board outline (§2.6).
    #[must_use]
    pub fn editable(&self, layers: &Layers, locked: bool, layer: usize) -> bool {
        !locked
            && !layers.is_locked(layer)
            && !(self.outline_locked
                && self.container == FrameContainer::Board
                && (layer == LAYER_DIMENSION || layer == LAYER_MILLING))
    }

    // ------------------------------------------------------------------ wires --

    /// `Wires.addByTwoPoints(start, end, layer)`: width 6 mil, continuous, round
    /// caps.
    pub fn add_wire(
        &mut self,
        layers: &Layers,
        start: EcadPoint2D,
        end: EcadPoint2D,
        layer: usize,
    ) -> Result<WireId, EcadError> {
        self.writable()?;
        check_coord(start, "start")?;
        check_coord(end, "end")?;
        if start == end {
            return Err(caller("the wire ends must differ"));
        }
        self.check_layer(layers, layer, LayerUse::Wire)?;
        let id = WireId::fresh();
        self.wires.push(DrawWire {
            id,
            start,
            end,
            layer,
            width: SIX_MIL_U,
            style: WireStyles::ContinuousWireStyle,
            curve: 0.0,
            locked: false,
            cap_styles: crate::outline::CapStyles::default(),
        });
        Ok(id)
    }

    /// `Wires.addByPath(points, width, layer)`: one wire per consecutive pair, all
    /// or nothing.
    pub fn add_wire_path(
        &mut self,
        layers: &Layers,
        points: &[EcadPoint2D],
        width: i32,
        layer: usize,
    ) -> Result<Vec<WireId>, EcadError> {
        self.writable()?;
        if points.len() < 2 {
            return Err(caller("a path needs at least two points"));
        }
        for (i, p) in points.iter().enumerate() {
            check_coord(*p, &format!("points[{i}]"))?;
            if i > 0 && points[i - 1] == *p {
                return Err(caller(format!("points[{i}] repeats the point before it")));
            }
        }
        check_size(width, 0, WIDTH_LIMIT_U, "the width")?;
        self.check_layer(layers, layer, LayerUse::Wire)?;
        let mut ids = Vec::new();
        for w in points.windows(2) {
            let id = WireId::fresh();
            self.wires.push(DrawWire {
                id,
                start: w[0],
                end: w[1],
                layer,
                width,
                style: WireStyles::ContinuousWireStyle,
                curve: 0.0,
                locked: false,
                cap_styles: crate::outline::CapStyles::default(),
            });
            ids.push(id);
        }
        Ok(ids)
    }

    /// A wire by id.
    #[must_use]
    pub fn wire(&self, id: WireId) -> Option<&DrawWire> {
        self.wires.iter().find(|w| w.id == id)
    }

    fn wire_mut(&mut self, layers: &Layers, id: WireId) -> Result<&mut DrawWire, EcadError> {
        let w = self
            .wires
            .iter()
            .find(|w| w.id == id)
            .ok_or_else(|| caller("the wire does not exist"))?;
        self.check_editable(layers, w.locked, w.layer)?;
        Ok(self
            .wires
            .iter_mut()
            .find(|w| w.id == id)
            .expect("found above"))
    }

    /// Sets both ends in one change.
    pub fn set_wire_points(
        &mut self,
        layers: &Layers,
        id: WireId,
        start: EcadPoint2D,
        end: EcadPoint2D,
    ) -> Result<(), EcadError> {
        check_coord(start, "start")?;
        check_coord(end, "end")?;
        if start == end {
            return Err(caller("the wire ends must differ"));
        }
        let w = self.wire_mut(layers, id)?;
        w.start = start;
        w.end = end;
        Ok(())
    }

    /// Sets the width (0..64 000 000).
    pub fn set_wire_width(
        &mut self,
        layers: &Layers,
        id: WireId,
        width: i32,
    ) -> Result<(), EcadError> {
        check_size(width, 0, WIDTH_LIMIT_U, "the width")?;
        self.wire_mut(layers, id)?.width = width;
        Ok(())
    }

    /// Sets the curve (−360 < c < 360; 0 = straight).
    pub fn set_wire_curve(
        &mut self,
        layers: &Layers,
        id: WireId,
        curve: f64,
    ) -> Result<(), EcadError> {
        if !(curve > -360.0 && curve < 360.0) {
            return Err(caller(
                "the curve must lie strictly between -360 and 360 degrees",
            ));
        }
        self.wire_mut(layers, id)?.curve = curve;
        Ok(())
    }

    /// Sets the cap style, the end style of the wire's outline. Only a curved
    /// wire's cap can change: a straight drawing wire always has round ends.
    pub fn set_wire_cap(
        &mut self,
        layers: &Layers,
        id: WireId,
        cap: Caps,
    ) -> Result<(), EcadError> {
        let w = self.wire_mut(layers, id)?;
        if w.curve == 0.0 {
            return Err(caller(
                "only a curved drawing wire can change its cap; a straight one is round-ended",
            ));
        }
        w.cap_styles.end_cap = cap.value();
        Ok(())
    }

    /// Sets the line style.
    pub fn set_wire_style(
        &mut self,
        layers: &Layers,
        id: WireId,
        style: WireStyles,
    ) -> Result<(), EcadError> {
        self.wire_mut(layers, id)?.style = style;
        Ok(())
    }

    /// Moves the wire to another layer.
    pub fn set_wire_layer(
        &mut self,
        layers: &Layers,
        id: WireId,
        layer: usize,
    ) -> Result<(), EcadError> {
        let from = self
            .wire(id)
            .map(|w| w.layer)
            .ok_or_else(|| caller("the wire does not exist"))?;
        self.check_relayer(layers, from, layer, LayerUse::Wire)?;
        self.wire_mut(layers, id)?.layer = layer;
        Ok(())
    }

    /// Deletes a wire.
    pub fn delete_wire(&mut self, layers: &Layers, id: WireId) -> Result<(), EcadError> {
        self.wire_mut(layers, id)?;
        self.wires.retain(|w| w.id != id);
        Ok(())
    }

    // ---------------------------------------------------------------- circles --

    /// `Circles.addByCenterRadius(center, radius, layer, width=0)`.
    pub fn add_circle(
        &mut self,
        layers: &Layers,
        center: EcadPoint2D,
        radius: i32,
        layer: usize,
        width: i32,
    ) -> Result<CircleId, EcadError> {
        Ok(self.add_circles(layers, &[center], radius, layer, width)?[0])
    }

    /// `Circles.addByCentersRadius(centers, radius, layer, width=0)`: all or nothing.
    pub fn add_circles(
        &mut self,
        layers: &Layers,
        centers: &[EcadPoint2D],
        radius: i32,
        layer: usize,
        width: i32,
    ) -> Result<Vec<CircleId>, EcadError> {
        self.writable()?;
        if centers.is_empty() {
            return Err(caller("at least one centre is required"));
        }
        for (i, c) in centers.iter().enumerate() {
            check_coord(*c, &format!("centers[{i}]"))?;
        }
        check_size(radius, 1, RADIUS_LIMIT_U, "the radius")?;
        check_size(width, 0, WIDTH_LIMIT_U, "the width")?;
        self.check_layer(layers, layer, LayerUse::Circle)?;
        Ok(centers
            .iter()
            .map(|c| {
                let id = CircleId::fresh();
                self.circles.push(Circle {
                    id,
                    center: *c,
                    radius,
                    width,
                    layer,
                    locked: false,
                });
                id
            })
            .collect())
    }

    /// A circle by id.
    #[must_use]
    pub fn circle(&self, id: CircleId) -> Option<&Circle> {
        self.circles.iter().find(|c| c.id == id)
    }

    fn circle_mut(&mut self, layers: &Layers, id: CircleId) -> Result<&mut Circle, EcadError> {
        let c = self
            .circle(id)
            .ok_or_else(|| caller("the circle does not exist"))?;
        let (locked, layer) = (c.locked, c.layer);
        self.check_editable(layers, locked, layer)?;
        if self.outline_locked
            && self.container == FrameContainer::Board
            && (layer == LAYER_DIMENSION || layer == LAYER_MILLING)
        {
            return Err(caller("the circle belongs to the locked board outline"));
        }
        Ok(self
            .circles
            .iter_mut()
            .find(|c| c.id == id)
            .expect("found above"))
    }

    /// Sets the centre (keeps the radius).
    pub fn set_circle_center(
        &mut self,
        layers: &Layers,
        id: CircleId,
        c: EcadPoint2D,
    ) -> Result<(), EcadError> {
        check_coord(c, "the centre")?;
        self.circle_mut(layers, id)?.center = c;
        Ok(())
    }

    /// Sets the radius (1..320 000 000).
    pub fn set_circle_radius(
        &mut self,
        layers: &Layers,
        id: CircleId,
        r: i32,
    ) -> Result<(), EcadError> {
        check_size(r, 1, RADIUS_LIMIT_U, "the radius")?;
        self.circle_mut(layers, id)?.radius = r;
        Ok(())
    }

    /// Sets the width (0..64 000 000).
    pub fn set_circle_width(
        &mut self,
        layers: &Layers,
        id: CircleId,
        w: i32,
    ) -> Result<(), EcadError> {
        check_size(w, 0, WIDTH_LIMIT_U, "the width")?;
        self.circle_mut(layers, id)?.width = w;
        Ok(())
    }

    /// Moves the circle to another layer.
    pub fn set_circle_layer(
        &mut self,
        layers: &Layers,
        id: CircleId,
        layer: usize,
    ) -> Result<(), EcadError> {
        let from = self
            .circle(id)
            .map(|c| c.layer)
            .ok_or_else(|| caller("the circle does not exist"))?;
        self.check_relayer(layers, from, layer, LayerUse::Circle)?;
        self.circle_mut(layers, id)?.layer = layer;
        Ok(())
    }

    /// Deletes a circle.
    pub fn delete_circle(&mut self, layers: &Layers, id: CircleId) -> Result<(), EcadError> {
        self.circle_mut(layers, id)?;
        self.circles.retain(|c| c.id != id);
        Ok(())
    }

    // ------------------------------------------------------------- rectangles --

    fn check_rect_angle(&self, angle: f64) -> Result<(), EcadError> {
        let ok = if self.container == FrameContainer::Sheet {
            is_schematic_angle(angle)
        } else {
            is_free_angle(angle)
        };
        if ok {
            Ok(())
        } else {
            Err(caller(format!("the angle {angle} is not allowed here")))
        }
    }

    /// `Rectangles.addByTwoPoints(c1, c2, layer, angle=0)`.
    pub fn add_rectangle(
        &mut self,
        layers: &Layers,
        c1: EcadPoint2D,
        c2: EcadPoint2D,
        layer: usize,
        angle: f64,
    ) -> Result<RectangleId, EcadError> {
        Ok(self.add_rectangles(layers, &[c1], &[c2], layer, angle)?[0])
    }

    /// `Rectangles.addByCenterSize(center, width, height, layer, angle=0)`: width
    /// and height even and positive.
    pub fn add_rectangle_center(
        &mut self,
        layers: &Layers,
        center: EcadPoint2D,
        width: i32,
        height: i32,
        layer: usize,
        angle: f64,
    ) -> Result<RectangleId, EcadError> {
        check_coord(center, "the centre")?;
        if width <= 0 || height <= 0 || width % 2 != 0 || height % 2 != 0 {
            return Err(caller("width and height must be even and greater than 0"));
        }
        let (hw, hh) = (width / 2, height / 2);
        let c1 = EcadPoint2D::create(center.x().saturating_sub(hw), center.y().saturating_sub(hh));
        let c2 = EcadPoint2D::create(center.x().saturating_add(hw), center.y().saturating_add(hh));
        self.add_rectangle(layers, c1, c2, layer, angle)
    }

    /// `Rectangles.addByPointPairs(points1, points2, layer, angle=0)`: all or
    /// nothing.
    pub fn add_rectangles(
        &mut self,
        layers: &Layers,
        points1: &[EcadPoint2D],
        points2: &[EcadPoint2D],
        layer: usize,
        angle: f64,
    ) -> Result<Vec<RectangleId>, EcadError> {
        self.writable()?;
        if points1.is_empty() {
            return Err(caller("at least one rectangle is required"));
        }
        if points1.len() != points2.len() {
            return Err(caller(format!(
                "points1 has {} items but points2 has {}",
                points1.len(),
                points2.len()
            )));
        }
        for (i, (a, b)) in points1.iter().zip(points2).enumerate() {
            check_coord(*a, &format!("points1[{i}]"))?;
            check_coord(*b, &format!("points2[{i}]"))?;
            if a.x() == b.x() || a.y() == b.y() {
                return Err(caller(format!(
                    "rectangle {i}: the corners must differ in X and Y"
                )));
            }
        }
        self.check_layer(layers, layer, LayerUse::Rectangle)?;
        self.check_rect_angle(angle)?;
        Ok(points1
            .iter()
            .zip(points2)
            .map(|(a, b)| {
                let id = RectangleId::fresh();
                self.rectangles.push(Rectangle {
                    id,
                    x1: a.x().min(b.x()),
                    y1: a.y().min(b.y()),
                    x2: a.x().max(b.x()),
                    y2: a.y().max(b.y()),
                    angle,
                    layer,
                    locked: false,
                });
                id
            })
            .collect())
    }

    /// A rectangle by id.
    #[must_use]
    pub fn rectangle(&self, id: RectangleId) -> Option<&Rectangle> {
        self.rectangles.iter().find(|r| r.id == id)
    }

    fn rectangle_mut(
        &mut self,
        layers: &Layers,
        id: RectangleId,
    ) -> Result<&mut Rectangle, EcadError> {
        let r = self
            .rectangle(id)
            .ok_or_else(|| caller("the rectangle does not exist"))?;
        self.check_editable(layers, r.locked, r.layer)?;
        Ok(self
            .rectangles
            .iter_mut()
            .find(|r| r.id == id)
            .expect("found above"))
    }

    /// Sets one corner coordinate (`which` 0..4 = x1, y1, x2, y2); the size must
    /// stay positive.
    pub fn set_rectangle_coord(
        &mut self,
        layers: &Layers,
        id: RectangleId,
        which: usize,
        v: i32,
    ) -> Result<(), EcadError> {
        if !(-COORD_LIMIT_U..=COORD_LIMIT_U).contains(&v) {
            return Err(caller("the coordinate is out of range"));
        }
        let r = self.rectangle_mut(layers, id)?;
        let (x1, y1, x2, y2) = match which {
            0 => (v, r.y1, r.x2, r.y2),
            1 => (r.x1, v, r.x2, r.y2),
            2 => (r.x1, r.y1, v, r.y2),
            _ => (r.x1, r.y1, r.x2, v),
        };
        if x1 >= x2 || y1 >= y2 {
            return Err(caller("the rectangle must keep a positive size"));
        }
        (r.x1, r.y1, r.x2, r.y2) = (x1, y1, x2, y2);
        Ok(())
    }

    /// `setCorners(c1, c2)`: normalised.
    pub fn set_rectangle_corners(
        &mut self,
        layers: &Layers,
        id: RectangleId,
        c1: EcadPoint2D,
        c2: EcadPoint2D,
    ) -> Result<(), EcadError> {
        check_coord(c1, "corner1")?;
        check_coord(c2, "corner2")?;
        if c1.x() == c2.x() || c1.y() == c2.y() {
            return Err(caller("the corners must differ in X and Y"));
        }
        let r = self.rectangle_mut(layers, id)?;
        r.x1 = c1.x().min(c2.x());
        r.y1 = c1.y().min(c2.y());
        r.x2 = c1.x().max(c2.x());
        r.y2 = c1.y().max(c2.y());
        Ok(())
    }

    /// Moves the rectangle so its centre is `c` (keeps the size).
    pub fn set_rectangle_center(
        &mut self,
        layers: &Layers,
        id: RectangleId,
        c: EcadPoint2D,
    ) -> Result<(), EcadError> {
        let r = self
            .rectangle(id)
            .ok_or_else(|| caller("the rectangle does not exist"))?;
        let (w, h) = (r.width(), r.height());
        let x1 = i64::from(c.x()) - w / 2;
        let y1 = i64::from(c.y()) - h / 2;
        let (x2, y2) = (x1 + w, y1 + h);
        let lim = i64::from(COORD_LIMIT_U);
        if [x1, y1, x2, y2].iter().any(|v| v.abs() > lim) {
            return Err(caller(
                "the moved rectangle would leave the coordinate range",
            ));
        }
        let r = self.rectangle_mut(layers, id)?;
        (r.x1, r.y1, r.x2, r.y2) = (x1 as i32, y1 as i32, x2 as i32, y2 as i32);
        Ok(())
    }

    /// Sets the angle.
    pub fn set_rectangle_angle(
        &mut self,
        layers: &Layers,
        id: RectangleId,
        angle: f64,
    ) -> Result<(), EcadError> {
        self.check_rect_angle(angle)?;
        self.rectangle_mut(layers, id)?.angle = angle;
        Ok(())
    }

    /// Moves the rectangle to another layer.
    pub fn set_rectangle_layer(
        &mut self,
        layers: &Layers,
        id: RectangleId,
        layer: usize,
    ) -> Result<(), EcadError> {
        let from = self
            .rectangle(id)
            .map(|r| r.layer)
            .ok_or_else(|| caller("the rectangle does not exist"))?;
        self.check_relayer(layers, from, layer, LayerUse::Rectangle)?;
        self.rectangle_mut(layers, id)?.layer = layer;
        Ok(())
    }

    /// Deletes a rectangle.
    pub fn delete_rectangle(&mut self, layers: &Layers, id: RectangleId) -> Result<(), EcadError> {
        self.rectangle_mut(layers, id)?;
        self.rectangles.retain(|r| r.id != id);
        Ok(())
    }

    // ------------------------------------------------------------------ holes --

    /// `Holes.addByCenterDrill(center, drill)`: board and package only; layer 45
    /// must be unlocked.
    pub fn add_hole(
        &mut self,
        layers: &Layers,
        center: EcadPoint2D,
        drill: i32,
    ) -> Result<HoleId, EcadError> {
        Ok(self.add_holes(layers, &[center], drill)?[0])
    }

    /// `Holes.addByCentersDrill(centers, drill)`: all or nothing.
    pub fn add_holes(
        &mut self,
        layers: &Layers,
        centers: &[EcadPoint2D],
        drill: i32,
    ) -> Result<Vec<HoleId>, EcadError> {
        self.writable()?;
        if !matches!(
            self.container,
            FrameContainer::Board | FrameContainer::Package
        ) {
            return Err(caller("holes exist only on boards and packages"));
        }
        if centers.is_empty() {
            return Err(caller("at least one centre is required"));
        }
        for (i, c) in centers.iter().enumerate() {
            check_coord(*c, &format!("centers[{i}]"))?;
        }
        check_size(drill, 1, WIDTH_LIMIT_U, "the drill")?;
        if layers.is_locked(LAYER_HOLES) {
            return Err(caller("layer 45 is locked"));
        }
        Ok(centers
            .iter()
            .map(|c| {
                let id = HoleId::fresh();
                self.holes.push(Hole {
                    id,
                    center: *c,
                    drill,
                    locked: false,
                });
                id
            })
            .collect())
    }

    /// A hole by id.
    #[must_use]
    pub fn hole(&self, id: HoleId) -> Option<&Hole> {
        self.holes.iter().find(|h| h.id == id)
    }

    fn hole_mut(&mut self, id: HoleId) -> Result<&mut Hole, EcadError> {
        self.writable()?;
        self.holes
            .iter_mut()
            .find(|h| h.id == id)
            .ok_or_else(|| caller("the hole does not exist"))
    }

    /// Sets the drill (1..64 000 000; allowed while locked).
    pub fn set_hole_drill(&mut self, id: HoleId, drill: i32) -> Result<(), EcadError> {
        check_size(drill, 1, WIDTH_LIMIT_U, "the drill")?;
        self.hole_mut(id)?.drill = drill;
        Ok(())
    }

    /// Sets the lock flag (allowed while locked).
    pub fn set_hole_locked(&mut self, id: HoleId, locked: bool) -> Result<(), EcadError> {
        self.hole_mut(id)?.locked = locked;
        Ok(())
    }

    /// Moves the hole; fails if locked or layer 45 is locked.
    pub fn set_hole_center(
        &mut self,
        layers: &Layers,
        id: HoleId,
        c: EcadPoint2D,
    ) -> Result<(), EcadError> {
        check_coord(c, "the centre")?;
        let locked = self
            .hole(id)
            .ok_or_else(|| caller("the hole does not exist"))?
            .locked;
        if locked || layers.is_locked(LAYER_HOLES) {
            return Err(caller("the hole is locked"));
        }
        self.hole_mut(id)?.center = c;
        Ok(())
    }

    /// Deletes a hole.
    pub fn delete_hole(&mut self, layers: &Layers, id: HoleId) -> Result<(), EcadError> {
        let locked = self
            .hole(id)
            .ok_or_else(|| caller("the hole does not exist"))?
            .locked;
        self.writable()?;
        if locked || layers.is_locked(LAYER_HOLES) {
            return Err(caller("the hole is locked"));
        }
        self.holes.retain(|h| h.id != id);
        Ok(())
    }

    // ------------------------------------------------------------------ texts --

    fn check_text_angle(&self, angle: f64) -> Result<(), EcadError> {
        self.check_rect_angle(angle)
    }

    fn check_text_input(&self, layers: &Layers, t: &TextInput) -> Result<(), EcadError> {
        if t.value.is_empty() {
            return Err(caller("the text must not be empty"));
        }
        check_coord(t.position, "the position")?;
        check_size(t.size, 1, WIDTH_LIMIT_U, "the size")?;
        check_size(t.ratio, 0, 31, "the ratio")?;
        check_size(t.line_distance, 0, 250, "the line distance")?;
        if t.font == Fonts::CustomFont {
            return Err(caller("the custom font cannot be chosen here"));
        }
        self.check_text_angle(t.angle)?;
        self.check_layer(layers, t.layer, LayerUse::Text)
    }

    /// `Texts.addByPosition(value, position, size, layer, angle=0, align)`.
    #[allow(clippy::too_many_arguments)] // one argument per API parameter
    pub fn add_text(
        &mut self,
        layers: &Layers,
        value: &str,
        position: EcadPoint2D,
        size: i32,
        layer: usize,
        angle: f64,
        align: TextAlignments,
    ) -> Result<TextId, EcadError> {
        let mut t = TextInput::new(value, position, size, layer);
        t.angle = angle;
        t.align = align;
        self.add_text_input(layers, &t)
    }

    /// `Texts.addByPositions(values, positions, size, layer, angle, align)`: all or
    /// nothing.
    #[allow(clippy::too_many_arguments)]
    pub fn add_texts(
        &mut self,
        layers: &Layers,
        values: &[&str],
        positions: &[EcadPoint2D],
        size: i32,
        layer: usize,
        angle: f64,
        align: TextAlignments,
    ) -> Result<Vec<TextId>, EcadError> {
        self.writable()?;
        if values.is_empty() {
            return Err(caller("at least one text is required"));
        }
        if values.len() != positions.len() {
            return Err(caller(format!(
                "values has {} items but positions has {}",
                values.len(),
                positions.len()
            )));
        }
        let inputs: Vec<TextInput> = values
            .iter()
            .zip(positions)
            .map(|(v, p)| {
                let mut t = TextInput::new(v, *p, size, layer);
                t.angle = angle;
                t.align = align;
                t
            })
            .collect();
        for t in &inputs {
            self.check_text_input(layers, t)?;
        }
        Ok(inputs.iter().map(|t| self.push_text(t)).collect())
    }

    /// `Texts.add(input)`: checks all properties together; the input stays usable.
    pub fn add_text_input(&mut self, layers: &Layers, t: &TextInput) -> Result<TextId, EcadError> {
        self.writable()?;
        self.check_text_input(layers, t)?;
        Ok(self.push_text(t))
    }

    fn push_text(&mut self, t: &TextInput) -> TextId {
        let id = TextId::fresh();
        self.texts.push(Text {
            id,
            value: t.value.clone(),
            position: t.position,
            size: t.size,
            layer: t.layer,
            angle: quantise_text_angle(t.angle),
            align: t.align,
            font: t.font,
            ratio: t.ratio,
            line_distance: t.line_distance,
            mirror: t.mirror,
            spin: t.spin,
            locked: false,
        });
        id
    }

    /// A text by id.
    #[must_use]
    pub fn text(&self, id: TextId) -> Option<&Text> {
        self.texts.iter().find(|t| t.id == id)
    }

    /// Changes a text through `edit`, then checks the result as a whole; a failing
    /// check changes nothing. Fails if the text is locked.
    pub fn edit_text(
        &mut self,
        layers: &Layers,
        id: TextId,
        edit: impl FnOnce(&mut TextInput),
    ) -> Result<(), EcadError> {
        self.writable()?;
        let t = self
            .text(id)
            .ok_or_else(|| caller("the text does not exist"))?;
        if t.locked {
            return Err(caller("the text is locked"));
        }
        let mut input = TextInput {
            value: t.value.clone(),
            position: t.position,
            size: t.size,
            layer: t.layer,
            angle: read_back_angle_01(t.angle),
            align: t.align,
            font: if t.font == Fonts::CustomFont {
                Fonts::ProportionalFont
            } else {
                t.font
            },
            ratio: t.ratio,
            line_distance: t.line_distance,
            mirror: t.mirror,
            spin: t.spin,
        };
        let old_layer = t.layer;
        let custom = t.font == Fonts::CustomFont;
        edit(&mut input);
        if custom && input.font == Fonts::ProportionalFont {
            // The font was not touched: keep the custom font.
            input.font = Fonts::CustomFont;
        }
        let mut check = input.clone();
        if check.font == Fonts::CustomFont {
            check.font = Fonts::ProportionalFont;
        }
        if check.layer != old_layer {
            self.check_relayer(layers, old_layer, check.layer, LayerUse::Text)?;
            check.layer = old_layer;
        }
        // The layer itself was checked above; the rest as at creation, on the old
        // layer when it did not change.
        let mut probe = check.clone();
        probe.layer = input.layer;
        if probe.layer == old_layer {
            if probe.value.is_empty() {
                return Err(caller("the text must not be empty"));
            }
            check_coord(probe.position, "the position")?;
            check_size(probe.size, 1, WIDTH_LIMIT_U, "the size")?;
            check_size(probe.ratio, 0, 31, "the ratio")?;
            check_size(probe.line_distance, 0, 250, "the line distance")?;
            self.check_text_angle(probe.angle)?;
        } else {
            self.check_text_input(layers, &probe)?;
        }
        let t = self
            .texts
            .iter_mut()
            .find(|t| t.id == id)
            .expect("found above");
        t.value = input.value;
        t.position = input.position;
        t.size = input.size;
        t.layer = input.layer;
        t.angle = quantise_text_angle(input.angle);
        t.align = input.align;
        t.font = input.font;
        t.ratio = input.ratio;
        t.line_distance = input.line_distance;
        t.mirror = input.mirror;
        t.spin = input.spin;
        Ok(())
    }

    /// Deletes a text.
    pub fn delete_text(&mut self, layers: &Layers, id: TextId) -> Result<(), EcadError> {
        let t = self
            .text(id)
            .ok_or_else(|| caller("the text does not exist"))?;
        self.check_editable(layers, t.locked, t.layer)?;
        self.texts.retain(|t| t.id != id);
        Ok(())
    }

    // ----------------------------------------------------------------- shapes --

    /// `PolyShapes.addByVertices(vertices, layer)`.
    pub fn add_poly_shape(
        &mut self,
        layers: &Layers,
        vertices: &[EcadPoint2D],
        layer: usize,
    ) -> Result<PolyShapeId, EcadError> {
        let curves = vec![0.0; vertices.len()];
        self.add_poly_shape_curves(layers, vertices, &curves, layer)
    }

    /// `PolyShapes.addByVerticesCurves(vertices, curves, layer)`: `curves[i]` bends
    /// edge `i`.
    pub fn add_poly_shape_curves(
        &mut self,
        layers: &Layers,
        vertices: &[EcadPoint2D],
        curves: &[f64],
        layer: usize,
    ) -> Result<PolyShapeId, EcadError> {
        self.writable()?;
        check_outline(vertices, curves)?;
        self.check_layer(layers, layer, LayerUse::Shape)?;
        let id = PolyShapeId::fresh();
        self.shapes.push(PolyShape {
            id,
            vertices: vertices.to_vec(),
            curves: curves.to_vec(),
            layer,
            edge_ids: vertices.iter().map(|_| WireId::fresh()).collect(),
            locked: false,
        });
        Ok(id)
    }

    /// A shape by id.
    #[must_use]
    pub fn poly_shape(&self, id: PolyShapeId) -> Option<&PolyShape> {
        self.shapes.iter().find(|s| s.id == id)
    }

    /// Moves a shape to another layer.
    pub fn set_poly_shape_layer(
        &mut self,
        layers: &Layers,
        id: PolyShapeId,
        layer: usize,
    ) -> Result<(), EcadError> {
        let s = self
            .poly_shape(id)
            .ok_or_else(|| caller("the shape does not exist"))?;
        let (locked, from) = (s.locked, s.layer);
        self.check_editable(layers, locked, from)?;
        self.check_relayer(layers, from, layer, LayerUse::Shape)?;
        self.shapes
            .iter_mut()
            .find(|s| s.id == id)
            .expect("found above")
            .layer = layer;
        Ok(())
    }

    /// Deletes a shape with its edges.
    pub fn delete_poly_shape(&mut self, layers: &Layers, id: PolyShapeId) -> Result<(), EcadError> {
        let s = self
            .poly_shape(id)
            .ok_or_else(|| caller("the shape does not exist"))?;
        self.check_editable(layers, s.locked, s.layer)?;
        self.shapes.retain(|s| s.id != id);
        Ok(())
    }

    /// Adds a cutout read from a file (no API creator).
    pub fn insert_poly_cutout(
        &mut self,
        vertices: &[EcadPoint2D],
        curves: &[f64],
        layer: usize,
    ) -> PolyCutoutId {
        let id = PolyCutoutId::fresh();
        self.cutouts.push(PolyCutout {
            id,
            vertices: vertices.to_vec(),
            curves: curves.to_vec(),
            layer,
            edge_ids: vertices.iter().map(|_| WireId::fresh()).collect(),
        });
        id
    }

    /// Moves a cutout to another layer.
    pub fn set_poly_cutout_layer(
        &mut self,
        layers: &Layers,
        id: PolyCutoutId,
        layer: usize,
    ) -> Result<(), EcadError> {
        self.writable()?;
        let from = self
            .cutouts
            .iter()
            .find(|c| c.id == id)
            .map(|c| c.layer)
            .ok_or_else(|| caller("the cutout does not exist"))?;
        if layers.is_locked(from) {
            return Err(caller("the cutout is locked"));
        }
        self.check_relayer(layers, from, layer, LayerUse::Shape)?;
        self.cutouts
            .iter_mut()
            .find(|c| c.id == id)
            .expect("found above")
            .layer = layer;
        Ok(())
    }

    /// Deletes a cutout.
    pub fn delete_poly_cutout(
        &mut self,
        layers: &Layers,
        id: PolyCutoutId,
    ) -> Result<(), EcadError> {
        self.writable()?;
        let layer = self
            .cutouts
            .iter()
            .find(|c| c.id == id)
            .map(|c| c.layer)
            .ok_or_else(|| caller("the cutout does not exist"))?;
        if layers.is_locked(layer) {
            return Err(caller("the cutout is locked"));
        }
        self.cutouts.retain(|c| c.id != id);
        Ok(())
    }

    // ---------------------------------------------------------------- splines --

    /// Adds a spline read from a file (no API creator).
    pub fn insert_spline(
        &mut self,
        control_points: &[EcadPoint2D],
        layer: usize,
        width: i32,
    ) -> SplineId {
        let id = SplineId::fresh();
        self.splines.push(Spline {
            id,
            control_points: control_points.to_vec(),
            layer,
            width,
            locked: false,
        });
        id
    }

    fn spline_mut(&mut self, id: SplineId) -> Result<&mut Spline, EcadError> {
        self.writable()?;
        self.splines
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or_else(|| caller("the spline does not exist"))
    }

    /// Sets the spline layer.
    pub fn set_spline_layer(
        &mut self,
        layers: &Layers,
        id: SplineId,
        layer: usize,
    ) -> Result<(), EcadError> {
        let s = self
            .splines
            .iter()
            .find(|s| s.id == id)
            .ok_or_else(|| caller("the spline does not exist"))?;
        let (locked, from) = (s.locked, s.layer);
        self.check_editable(layers, locked, from)?;
        self.check_relayer(layers, from, layer, LayerUse::Wire)?;
        self.spline_mut(id)?.layer = layer;
        Ok(())
    }

    /// Sets the spline width.
    pub fn set_spline_width(
        &mut self,
        layers: &Layers,
        id: SplineId,
        width: i32,
    ) -> Result<(), EcadError> {
        check_size(width, 0, WIDTH_LIMIT_U, "the width")?;
        let s = self
            .splines
            .iter()
            .find(|s| s.id == id)
            .ok_or_else(|| caller("the spline does not exist"))?;
        self.check_editable(layers, s.locked, s.layer)?;
        self.spline_mut(id)?.width = width;
        Ok(())
    }

    /// Sets the spline lock flag.
    pub fn set_spline_locked(&mut self, id: SplineId, locked: bool) -> Result<(), EcadError> {
        self.spline_mut(id)?.locked = locked;
        Ok(())
    }

    // ------------------------------------------------------------- dimensions --

    fn push_dimension(
        &mut self,
        layers: &Layers,
        kind: DimensionTypes,
        p: [EcadPoint2D; 3],
        layer: usize,
    ) -> Result<DimensionId, EcadError> {
        self.writable()?;
        for (i, q) in p.iter().enumerate() {
            check_coord(*q, &format!("point {}", i + 1))?;
        }
        let width = MM_013_U;
        let (p1, p2, p3) = adjust_dimension(kind, p[0], p[1], p[2], width)?;
        self.check_layer(layers, layer, LayerUse::Dimension)?;
        let id = DimensionId::fresh();
        self.dimensions.push(Dimension {
            id,
            kind,
            p1,
            p2,
            p3,
            layer,
            size: SEVENTY_MIL_U,
            ratio: 8,
            width,
            unit: GridUnits::MMGridUnit,
            precision: 2,
            unit_visible: false,
            extension_width: 0,
            extension_length: 0,
            extension_offset: 0,
            locked: false,
        });
        Ok(id)
    }

    /// `Dimensions.addDistance(p1, p2, linePosition, layer, type=Parallel)`: type
    /// Parallel, Horizontal or Vertical.
    pub fn add_distance_dimension(
        &mut self,
        layers: &Layers,
        p1: EcadPoint2D,
        p2: EcadPoint2D,
        line_position: EcadPoint2D,
        layer: usize,
        kind: DimensionTypes,
    ) -> Result<DimensionId, EcadError> {
        if !matches!(
            kind,
            DimensionTypes::ParallelDimensionType
                | DimensionTypes::HorizontalDimensionType
                | DimensionTypes::VerticalDimensionType
        ) {
            return Err(caller("a distance is parallel, horizontal or vertical"));
        }
        self.push_dimension(layers, kind, [p1, p2, line_position], layer)
    }

    /// `Dimensions.addRadius(center, pointOnCircle, textPosition, layer)`.
    pub fn add_radius_dimension(
        &mut self,
        layers: &Layers,
        center: EcadPoint2D,
        on_circle: EcadPoint2D,
        text_position: EcadPoint2D,
        layer: usize,
    ) -> Result<DimensionId, EcadError> {
        self.push_dimension(
            layers,
            DimensionTypes::RadiusDimensionType,
            [center, on_circle, text_position],
            layer,
        )
    }

    /// `Dimensions.addDiameter(p1, p2, linePosition, layer)`.
    pub fn add_diameter_dimension(
        &mut self,
        layers: &Layers,
        p1: EcadPoint2D,
        p2: EcadPoint2D,
        line_position: EcadPoint2D,
        layer: usize,
    ) -> Result<DimensionId, EcadError> {
        self.push_dimension(
            layers,
            DimensionTypes::DiameterDimensionType,
            [p1, p2, line_position],
            layer,
        )
    }

    /// `Dimensions.addAngle(vertex, start, end, layer)`.
    pub fn add_angle_dimension(
        &mut self,
        layers: &Layers,
        vertex: EcadPoint2D,
        start: EcadPoint2D,
        end: EcadPoint2D,
        layer: usize,
    ) -> Result<DimensionId, EcadError> {
        self.push_dimension(
            layers,
            DimensionTypes::AngleDimensionType,
            [vertex, start, end],
            layer,
        )
    }

    /// `Dimensions.addLeader(arrow, bend, end, layer)`.
    pub fn add_leader(
        &mut self,
        layers: &Layers,
        arrow: EcadPoint2D,
        bend: EcadPoint2D,
        end: EcadPoint2D,
        layer: usize,
    ) -> Result<DimensionId, EcadError> {
        self.push_dimension(
            layers,
            DimensionTypes::LeaderDimensionType,
            [arrow, bend, end],
            layer,
        )
    }

    /// A dimension by id.
    #[must_use]
    pub fn dimension(&self, id: DimensionId) -> Option<&Dimension> {
        self.dimensions.iter().find(|d| d.id == id)
    }

    fn dimension_mut(
        &mut self,
        layers: &Layers,
        id: DimensionId,
    ) -> Result<&mut Dimension, EcadError> {
        let d = self
            .dimension(id)
            .ok_or_else(|| caller("the dimension does not exist"))?;
        self.check_editable(layers, d.locked, d.layer)?;
        Ok(self
            .dimensions
            .iter_mut()
            .find(|d| d.id == id)
            .expect("found above"))
    }

    /// `setPoints(p1, p2, p3)` (and the single-point setters): the dependent point
    /// is re-adjusted as at creation.
    pub fn set_dimension_points(
        &mut self,
        layers: &Layers,
        id: DimensionId,
        p1: EcadPoint2D,
        p2: EcadPoint2D,
        p3: EcadPoint2D,
    ) -> Result<(), EcadError> {
        for (i, q) in [p1, p2, p3].iter().enumerate() {
            check_coord(*q, &format!("point {}", i + 1))?;
        }
        let d = self.dimension_mut(layers, id)?;
        let (a, b, c) = adjust_dimension(d.kind, p1, p2, p3, d.width)?;
        (d.p1, d.p2, d.p3) = (a, b, c);
        Ok(())
    }

    /// Changes the kind: the points keep their coordinates and take the new
    /// meaning, re-adjusted.
    pub fn set_dimension_type(
        &mut self,
        layers: &Layers,
        id: DimensionId,
        kind: DimensionTypes,
    ) -> Result<(), EcadError> {
        let d = self.dimension_mut(layers, id)?;
        let (a, b, c) = adjust_dimension(kind, d.p1, d.p2, d.p3, d.width)?;
        (d.p1, d.p2, d.p3, d.kind) = (a, b, c, kind);
        Ok(())
    }

    /// Changes the text and line settings through `edit`, checking the ranges.
    pub fn edit_dimension(
        &mut self,
        layers: &Layers,
        id: DimensionId,
        edit: impl FnOnce(&mut DimensionStyle),
    ) -> Result<(), EcadError> {
        let d = self
            .dimension(id)
            .ok_or_else(|| caller("the dimension does not exist"))?;
        let kind = d.kind;
        let mut s = DimensionStyle {
            size: d.size,
            ratio: d.ratio,
            width: d.width,
            unit: d.unit,
            precision: d.precision,
            unit_visible: d.unit_visible,
            extension_width: d.extension_width,
            extension_length: d.extension_length,
            extension_offset: d.extension_offset,
        };
        let before = s;
        edit(&mut s);
        check_size(s.size, 1, WIDTH_LIMIT_U, "the size")?;
        check_size(s.ratio, 0, 31, "the ratio")?;
        check_size(s.width, 0, WIDTH_LIMIT_U, "the width")?;
        check_size(s.precision, 0, 9, "the precision")?;
        check_size(s.extension_width, 0, WIDTH_LIMIT_U, "the extension width")?;
        check_size(s.extension_length, 0, WIDTH_LIMIT_U, "the extension length")?;
        check_size(s.extension_offset, 0, WIDTH_LIMIT_U, "the extension offset")?;
        let leader = kind == DimensionTypes::LeaderDimensionType;
        let angle = kind == DimensionTypes::AngleDimensionType;
        if leader && (s.size != before.size || s.ratio != before.ratio) {
            return Err(caller("a leader has no text"));
        }
        if (leader || angle) && (s.unit != before.unit || s.unit_visible != before.unit_visible) {
            return Err(caller("this dimension shows no unit"));
        }
        let offset_kinds = matches!(
            kind,
            DimensionTypes::ParallelDimensionType
                | DimensionTypes::HorizontalDimensionType
                | DimensionTypes::VerticalDimensionType
                | DimensionTypes::DiameterDimensionType
        );
        if !offset_kinds && s.extension_offset != before.extension_offset {
            return Err(caller("this dimension has no extension offset"));
        }
        let d = self.dimension_mut(layers, id)?;
        d.size = s.size;
        d.ratio = s.ratio;
        d.width = s.width;
        d.unit = s.unit;
        d.precision = s.precision;
        d.unit_visible = s.unit_visible;
        d.extension_width = s.extension_width;
        d.extension_length = s.extension_length;
        d.extension_offset = s.extension_offset;
        Ok(())
    }

    /// Moves a dimension to another layer.
    pub fn set_dimension_layer(
        &mut self,
        layers: &Layers,
        id: DimensionId,
        layer: usize,
    ) -> Result<(), EcadError> {
        let from = self
            .dimension(id)
            .map(|d| d.layer)
            .ok_or_else(|| caller("the dimension does not exist"))?;
        if from != layer {
            self.check_layer(layers, layer, LayerUse::Dimension)?;
        }
        self.dimension_mut(layers, id)?.layer = layer;
        Ok(())
    }

    /// Deletes a dimension.
    pub fn delete_dimension(&mut self, layers: &Layers, id: DimensionId) -> Result<(), EcadError> {
        self.dimension_mut(layers, id)?;
        self.dimensions.retain(|d| d.id != id);
        Ok(())
    }
}

/// The text and line settings of a dimension.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DimensionStyle {
    /// Text size.
    pub size: i32,
    /// Text ratio.
    pub ratio: i32,
    /// Line width.
    pub width: i32,
    /// Unit.
    pub unit: GridUnits,
    /// Precision.
    pub precision: i32,
    /// Unit shown.
    pub unit_visible: bool,
    /// Extension line width.
    pub extension_width: i32,
    /// Extension line length.
    pub extension_length: i32,
    /// Extension line offset.
    pub extension_offset: i32,
}

/// The points of a closed outline with arcs replaced by 16 straight pieces each.
pub(crate) fn outline_polyline(vertices: &[EcadPoint2D], curves: &[f64]) -> Vec<(f64, f64)> {
    let n = vertices.len();
    let mut out = Vec::new();
    for i in 0..n {
        let (a, b) = (vertices[i], vertices[(i + 1) % n]);
        let c = curves.get(i).copied().unwrap_or(0.0);
        out.push((f64::from(a.x()), f64::from(a.y())));
        if c != 0.0 {
            let (cx, cy, r) = arc_geometry(a, b, c);
            let a0 = (f64::from(a.y()) - cy).atan2(f64::from(a.x()) - cx);
            for k in 1..16 {
                let t = a0 + c.to_radians() * f64::from(k) / 16.0;
                out.push((cx + r * t.cos(), cy + r * t.sin()));
            }
        }
    }
    out
}

/// Whether segments (a, b) and (c, d) cross or touch.
fn segments_meet(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    let orient = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| {
        let v = (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0);
        if v > 0.0 {
            1
        } else if v < 0.0 {
            -1
        } else {
            0
        }
    };
    let on = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| {
        r.0 >= p.0.min(q.0) && r.0 <= p.0.max(q.0) && r.1 >= p.1.min(q.1) && r.1 <= p.1.max(q.1)
    };
    let (o1, o2, o3, o4) = (
        orient(a, b, c),
        orient(a, b, d),
        orient(c, d, a),
        orient(c, d, b),
    );
    if o1 != o2 && o3 != o4 && o1 != 0 && o2 != 0 && o3 != 0 && o4 != 0 {
        return true;
    }
    (o1 == 0 && on(a, b, c))
        || (o2 == 0 && on(a, b, d))
        || (o3 == 0 && on(c, d, a))
        || (o4 == 0 && on(c, d, b))
}

/// The checks of a closed outline: enough vertices, coordinates in range,
/// consecutive vertices (last against first too) differ, curves in range, the
/// outline encloses area and does not cross itself. Errors name `vertices[i]`.
pub(crate) fn check_outline(vertices: &[EcadPoint2D], curves: &[f64]) -> Result<(), EcadError> {
    if curves.len() != vertices.len() {
        return Err(caller(format!(
            "there are {} vertices but {} curves",
            vertices.len(),
            curves.len()
        )));
    }
    let curved = curves.iter().any(|c| *c != 0.0);
    let need = if curved { 2 } else { 3 };
    if vertices.len() < need {
        return Err(caller(format!("an outline needs at least {need} vertices")));
    }
    let n = vertices.len();
    for (i, v) in vertices.iter().enumerate() {
        check_coord(*v, &format!("vertices[{i}]"))?;
        if vertices[(i + 1) % n] == *v {
            return Err(caller(format!(
                "vertices[{}] repeats the vertex before it",
                (i + 1) % n
            )));
        }
    }
    for (i, c) in curves.iter().enumerate() {
        if !(*c > -360.0 && *c < 360.0) {
            return Err(caller(format!(
                "curves[{i}] must lie strictly between -360 and 360"
            )));
        }
    }
    let poly = outline_polyline(vertices, curves);
    let m = poly.len();
    let area: f64 = (0..m)
        .map(|i| {
            let (a, b) = (poly[i], poly[(i + 1) % m]);
            a.0 * b.1 - b.0 * a.1
        })
        .sum();
    if area == 0.0 {
        return Err(caller("the outline encloses no area"));
    }
    for i in 0..m {
        for j in i + 1..m {
            let adjacent = j == i + 1 || (i == 0 && j == m - 1);
            if adjacent {
                continue;
            }
            if segments_meet(poly[i], poly[(i + 1) % m], poly[j], poly[(j + 1) % m]) {
                return Err(caller("the outline crosses itself"));
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layers::DocumentKind;

    fn p(x: i32, y: i32) -> EcadPoint2D {
        EcadPoint2D::create(x, y)
    }

    fn board() -> (Drawing, Layers) {
        (
            Drawing::new(FrameContainer::Board),
            Layers::new(DocumentKind::Board),
        )
    }

    #[test]
    fn only_curved_wires_change_their_cap_which_is_the_outline_end_style() {
        let (mut d, l) = board();
        let id = d.add_wire(&l, p(0, 0), p(100, 0), 21).unwrap();
        assert!(d.set_wire_cap(&l, id, Caps::FlatCap).is_err());
        assert_eq!(d.wire(id).unwrap().cap(), Caps::RoundCap);
        d.set_wire_curve(&l, id, 90.0).unwrap();
        d.set_wire_cap(&l, id, Caps::FlatCap).unwrap();
        let w = d.wire(id).unwrap();
        assert_eq!(w.cap(), Caps::FlatCap);
        assert_eq!(w.cap_styles().end_cap, 0);
        assert_eq!(w.shape().styles.end_cap, 0);
    }

    #[test]
    fn wires_take_the_defaults_and_follow_the_layer_rules() {
        let (mut d, l) = board();
        let id = d.add_wire(&l, p(0, 0), p(100, 0), 21).unwrap();
        let w = d.wire(id).unwrap();
        assert_eq!(
            (w.width(), w.cap(), w.style()),
            (SIX_MIL_U, Caps::RoundCap, WireStyles::ContinuousWireStyle)
        );
        assert_eq!(w.cap_styles(), crate::outline::CapStyles::default());
        let shape = w.shape();
        assert_eq!(
            (shape.start, shape.end, shape.width, shape.curve),
            ((0, 0), (100, 0), SIX_MIL_U, 0)
        );
        assert!(d.add_wire(&l, p(0, 0), p(0, 0), 21).is_err(), "ends differ");
        assert!(
            d.add_wire(&l, p(0, 0), p(1, 0), 1).is_err(),
            "copper on a board"
        );
        for layer in [17, 18, 19, 23, 24] {
            assert!(d.add_wire(&l, p(0, 0), p(1, 0), layer).is_err(), "{layer}");
        }
        let mut s = Drawing::new(FrameContainer::Sheet);
        let sl = Layers::new(DocumentKind::Schematic);
        assert!(
            s.add_wire(&sl, p(0, 0), p(1, 0), 91).is_err(),
            "net layer on a sheet"
        );
        assert!(s.add_wire(&sl, p(0, 0), p(1, 0), 94).is_ok());
        // A path is all or nothing.
        let n = d.wires().len();
        assert!(
            d.add_wire_path(&l, &[p(0, 0), p(1, 0), p(1, 0)], 10, 21)
                .is_err()
        );
        assert_eq!(d.wires().len(), n);
        assert_eq!(
            d.add_wire_path(&l, &[p(0, 0), p(1, 0), p(1, 1)], 10, 21)
                .unwrap()
                .len(),
            2
        );
    }

    #[test]
    fn curved_wires_report_their_arc_and_length() {
        let (mut d, l) = board();
        let id = d.add_wire(&l, p(1000, 0), p(-1000, 0), 21).unwrap();
        d.set_wire_curve(&l, id, 180.0).unwrap();
        let w = d.wire(id).unwrap();
        let arc = w.arc().unwrap();
        assert_eq!((arc.xc, arc.yc, arc.radius), (0, 0, 1000));
        assert_eq!((arc.angle1, arc.angle2), (0.0, 180.0));
        assert!((w.length() - std::f64::consts::PI * 1000.0).abs() < 1e-6);
        // Clockwise: the arc runs from the end point.
        d.set_wire_curve(&l, id, -90.0).unwrap();
        let arc = d.wire(id).unwrap().arc().unwrap();
        assert_eq!((arc.x1, arc.y1), (-1000, 0));
        assert!(d.set_wire_curve(&l, id, 360.0).is_err());
        assert!(d.wire(id).unwrap().arc().is_some());
        d.set_wire_curve(&l, id, 0.0).unwrap();
        assert!(d.wire(id).unwrap().arc().is_none());
    }

    #[test]
    fn circles_rectangles_and_holes_check_their_ranges() {
        let (mut d, mut l) = board();
        assert!(d.add_circle(&l, p(0, 0), 0, 21, 0).is_err());
        assert!(
            d.add_circle(&l, p(0, 0), 1, 42, 0).is_err(),
            "no circle on 42"
        );
        let c = d.add_circle(&l, p(0, 0), 10, 20, 0).unwrap();
        assert_eq!(d.circle(c).unwrap().diameter(), 20);
        d.set_outline_locked(true);
        assert!(
            d.add_circle(&l, p(0, 0), 10, 20, 0).is_err(),
            "outline locked"
        );
        assert!(d.delete_circle(&l, c).is_err());
        let r = d.add_rectangle(&l, p(10, 10), p(0, 0), 21, 0.0).unwrap();
        assert_eq!(d.rectangle(r).unwrap().lower_left(), p(0, 0));
        assert!(d.add_rectangle(&l, p(0, 0), p(0, 5), 21, 0.0).is_err());
        assert!(
            d.add_rectangle_center(&l, p(0, 0), 3, 4, 21, 0.0).is_err(),
            "odd width"
        );
        assert!(
            d.set_rectangle_coord(&l, r, 0, 10).is_err(),
            "size stays positive"
        );
        let mut s = Drawing::new(FrameContainer::Sheet);
        let sl = Layers::new(DocumentKind::Schematic);
        assert!(s.add_rectangle(&sl, p(0, 0), p(5, 5), 94, 45.0).is_err());
        assert!(s.add_rectangle(&sl, p(0, 0), p(5, 5), 94, 90.0).is_ok());
        assert!(s.add_hole(&sl, p(0, 0), 10).is_err(), "no holes on a sheet");
        let h = d.add_hole(&l, p(0, 0), 10).unwrap();
        d.set_hole_locked(h, true).unwrap();
        d.set_hole_drill(h, 20).unwrap();
        assert!(d.set_hole_center(&l, h, p(5, 5)).is_err());
        l.item_by_number_mut(45).unwrap().set_locked(true);
        assert!(d.add_hole(&l, p(0, 0), 10).is_err());
    }

    #[test]
    fn texts_check_together_and_quantise_the_angle() {
        let (mut d, l) = board();
        let mut t = TextInput::new(">NAME", p(0, 0), 1000, 25);
        t.angle = 0.04;
        let id = d.add_text_input(&l, &t).unwrap();
        assert_eq!(d.text(id).unwrap().angle(), 0.0, "stored in 1/4096 turns");
        t.ratio = 32;
        assert!(d.add_text_input(&l, &t).is_err());
        assert!(
            d.add_text(
                &l,
                "",
                p(0, 0),
                10,
                25,
                0.0,
                TextAlignments::BottomLeftTextAlignment
            )
            .is_err()
        );
        assert!(
            d.add_text(
                &l,
                "x",
                p(0, 0),
                10,
                42,
                0.0,
                TextAlignments::BottomLeftTextAlignment
            )
            .is_err()
        );
        d.edit_text(&l, id, |t| t.line_distance = 100).unwrap();
        assert_eq!(d.text(id).unwrap().line_pitch(), 2000);
        assert!(d.edit_text(&l, id, |t| t.size = 0).is_err());
        assert_eq!(
            d.text(id).unwrap().size(),
            1000,
            "a failing edit changes nothing"
        );
    }

    #[test]
    fn shapes_must_enclose_area_without_crossing() {
        let (mut d, l) = board();
        let sq = [p(0, 0), p(10, 0), p(10, 10), p(0, 10)];
        let id = d.add_poly_shape(&l, &sq, 21).unwrap();
        assert_eq!(d.poly_shape(id).unwrap().wires().len(), 4);
        let bow = [p(0, 0), p(10, 10), p(10, 0), p(0, 10)];
        assert!(d.add_poly_shape(&l, &bow, 21).is_err());
        assert!(
            d.add_poly_shape(&l, &[p(0, 0), p(10, 0), p(20, 0)], 21)
                .is_err()
        );
        assert!(
            d.add_poly_shape(&l, &[p(0, 0), p(10, 0), p(10, 10), p(0, 0)], 21)
                .is_err()
        );
        // Two vertices with a bulge enclose area.
        assert!(
            d.add_poly_shape_curves(&l, &[p(0, 0), p(10, 0)], &[180.0, 0.0], 21)
                .is_ok()
        );
    }

    #[test]
    fn dimensions_place_their_dependent_point() {
        let (mut d, l) = board();
        let id = d
            .add_distance_dimension(
                &l,
                p(0, 0),
                p(100, 0),
                p(30, 40),
                47,
                DimensionTypes::ParallelDimensionType,
            )
            .unwrap();
        assert_eq!(d.dimension(id).unwrap().point3(), p(50, 40));
        let h = d
            .add_distance_dimension(
                &l,
                p(0, 0),
                p(100, 50),
                p(7, 80),
                47,
                DimensionTypes::HorizontalDimensionType,
            )
            .unwrap();
        assert_eq!(d.dimension(h).unwrap().point3(), p(50, 80));
        assert_eq!(d.dimension(h).unwrap().value(), Some(100.0));
        let dia = d
            .add_diameter_dimension(&l, p(0, 0), p(100, 0), p(300, 0), 47)
            .unwrap();
        assert_eq!(d.dimension(dia).unwrap().point3(), p(100, 0));
        let a = d
            .add_angle_dimension(&l, p(0, 0), p(10, 0), p(0, 50), 47)
            .unwrap();
        let dim = d.dimension(a).unwrap();
        assert_eq!(dim.point2(), p(50, 0), "start moved onto the arc");
        assert_eq!(dim.value(), Some(90.0));
        // The radius text clamps along the radius, keeping its sideways offset.
        let r = d
            .add_radius_dimension(&l, p(0, 0), p(1000, 0), p(-50, 30), 47)
            .unwrap();
        assert_eq!(d.dimension(r).unwrap().point3(), p(0, 30));
        assert!(d.add_leader(&l, p(0, 0), p(0, 0), p(5, 5), 47).is_err());
        assert!(
            d.add_leader(&l, p(0, 0), p(1, 0), p(5, 5), 41).is_err(),
            "no restrict layers"
        );
        assert!(
            d.set_dimension_type(&l, h, DimensionTypes::VerticalDimensionType)
                .is_ok()
        );
        assert!(d.edit_dimension(&l, a, |s| s.unit_visible = true).is_err());
        assert!(d.edit_dimension(&l, id, |s| s.precision = 10).is_err());
    }

    #[test]
    fn restrict_objects_stay_on_their_layer_and_embedded_drawings_are_read_only() {
        let (mut d, l) = board();
        let id = d.add_wire(&l, p(0, 0), p(10, 0), 41).unwrap();
        assert!(d.set_wire_layer(&l, id, 21).is_err());
        assert!(d.set_wire_layer(&l, id, 41).is_ok());
        let mut pkg = Drawing::new(FrameContainer::Package);
        pkg.set_embedded(true);
        let pl = Layers::new(DocumentKind::Library);
        assert!(pkg.add_wire(&pl, p(0, 0), p(1, 0), 21).is_err());
        let mut sym = Drawing::new(FrameContainer::Symbol);
        assert!(
            sym.add_wire(&pl, p(0, 0), p(1, 0), 21).is_err(),
            "no board layers in a symbol"
        );
        assert!(sym.add_wire(&pl, p(0, 0), p(1, 0), 94).is_ok());
    }
}
