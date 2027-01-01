//! Associative sheet-metal designs. Timeline entries store sketch and edge
//! selections plus model parameters. The folded and flat solids share one
//! sheet-metal history rebuilt from these inputs.
use crate::assets::{AssetOp, SheetPattern};
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::{FeatureGeometry, SketchPlane, SketchProfile, profiles_of};
use crate::geometry::{PathLookup, PathSegment};
use crate::journal::Op;
use crate::types::{BodyKey, ComponentKey, EntryKey};
use cw_brep::BRepBody;
use cw_features::{
    Component, FeatureClass, ValueInput,
    extrude::{ProfileGeometry, ProfileShape},
};
use cw_math::{Point3, Vector3};
/// Developed geometry, including bend and extent lines.
pub use cw_sheetmetal::flatpattern::FlatPattern;
use cw_sheetmetal::{
    body::SheetBody,
    corner::CornerClosureFeatures,
    enums::FoldBendLinePositionTypes,
    enums::LoftedFlangeFormingTypes,
    enums::{BendPositionTypes, FlangeHeightDatumTypes, FlangeOrientations},
    fillet_chamfer::{SheetMetalChamferFeatures, SheetMetalFilletFeatures},
    flanges::{FlangeFeatureInput, FlangeFeatures},
    flatpattern::ComponentFlatPattern,
    fold::{FoldFeatures, FoldSketchLine},
    hem::HemFeatures,
    jog::Jog,
    join::JoinByBendFeatures,
    lofted::LoftedFlangeFeatures,
    rip::{RipFeatures, RipPointEntity},
    rules::SheetMetalRule,
    rules::SheetMetalRules,
    timeline::Timeline,
    unfold::{RefoldFeatures, UnfoldFeatures},
};
use serde::{Deserialize, Serialize};

/// A region or open section in a sketch. Curve positions follow path order.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SheetSection {
    /// A closed sketch region.
    Profile(usize),
    /// A chain of straight sketch segments.
    Chain(Vec<usize>),
}

/// Method of forming the walls between two profiles.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LoftForm {
    /// Smooth forming with a die.
    Die,
    /// Control each curved section by a number of facets.
    Count,
    /// Maximum departure of a chord from its curve.
    Chord,
    /// Maximum angle subtended by a facet.
    Angle,
    /// Maximum distance along a facet.
    Distance,
}
impl LoftForm {
    fn role(self) -> Option<&'static str> {
        match self {
            Self::Die => None,
            Self::Count => Some("FacetCount"),
            Self::Chord => Some("ChordTolerance"),
            Self::Angle => Some("FacetAngle"),
            Self::Distance => Some("FacetDistance"),
        }
    }
}

/// Dimensions and forming control of a lofted flange.
#[derive(Clone, Copy, Debug)]
pub struct LoftedSize<'a> {
    /// Gauge expression.
    pub thickness: &'a str,
    /// Internal radius expression.
    pub radius: &'a str,
    /// Which side of the reference profiles to thicken.
    pub side: SheetSide,
    /// Forming process and facet control.
    pub forming: LoftForm,
    /// Expression for the selected facet control, unused for a die.
    pub limit: &'a str,
}

/// The placement of a base flange relative to its profile plane.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SheetSide {
    /// Along the plane normal.
    Positive,
    /// Against the plane normal.
    Negative,
    /// Half the thickness on either side.
    Centered,
}

/// Material orientation, bend radius and extents for an open sketch profile.
#[derive(Clone, Copy, Debug)]
pub struct ContourSize<'a> {
    /// Thickness expression.
    pub thickness: &'a str,
    /// Internal radius expression.
    pub radius: &'a str,
    /// One side's extrusion distance.
    pub height: &'a str,
    /// Apply the same distance in the opposite direction too.
    pub symmetric: bool,
    /// Material orientation.
    pub side: SheetSide,
}

/// Sheet returns, sharing a single history class and operation input.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum HemStyle {
    /// A closed return with a narrow clearance.
    Flat,
    /// A return with an explicit clearance.
    Open,
    /// A circular curl.
    Rolled,
    /// A return tangent to its curl.
    Teardrop,
    /// A curled bead with a defined clearance.
    Rope,
    /// A two-fold return.
    Double,
}

/// Editable expression inputs for a hem.
#[derive(Clone, Copy, Debug)]
pub struct HemSize<'a> {
    /// Cross section.
    pub style: HemStyle,
    /// Straight leg length.
    pub length: &'a str,
    /// Gap between the sheet and its return.
    pub gap: &'a str,
    /// Inside roll radius.
    pub radius: &'a str,
    /// Included roll angle.
    pub angle: &'a str,
    /// Return setback for a double hem.
    pub setback: &'a str,
    /// Reverse bend sense.
    pub flipped: bool,
    /// Tangent-to-side bend position.
    pub tangent: bool,
}
impl<'a> HemSize<'a> {
    fn parameters(self) -> (Vec<&'static str>, Vec<&'a str>) {
        let mut roles = vec![];
        let mut inputs = vec![];
        let shape = self.style;
        if shape != HemStyle::Rolled {
            roles.push(HEIGHT);
            inputs.push(self.length)
        }
        if !matches!(shape, HemStyle::Flat | HemStyle::Rolled) {
            roles.push(GAP);
            inputs.push(self.gap)
        }
        if matches!(
            shape,
            HemStyle::Rolled | HemStyle::Rope | HemStyle::Teardrop
        ) {
            roles.push(RADIUS);
            inputs.push(self.radius)
        }
        if shape == HemStyle::Rolled {
            roles.push(ANGLE);
            inputs.push(self.angle)
        }
        if shape == HemStyle::Double {
            roles.push(SETBACK);
            inputs.push(self.setback)
        }
        (roles, inputs)
    }
}

/// Location of the sketch line on the developed bend, or a two-bend step.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum BendMode {
    /// The line is the start of the bend.
    Start,
    /// The line bisects the allowance.
    Center,
    /// The line is the end of the bend.
    End,
    /// Two opposite bends with a straight web.
    Jog,
}
/// Corner treatment of the edges that span the sheet thickness.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CornerTreatment {
    /// A circular arc tangent to the two surrounding edges.
    Fillet,
    /// A straight cut at equal distances from the corner.
    Chamfer,
}
impl CornerTreatment {
    fn role(self) -> &'static str {
        match self {
            Self::Fillet => "Radius",
            Self::Chamfer => "Distance",
        }
    }
    fn class(self) -> FeatureClass {
        match self {
            Self::Fillet => FeatureClass::SheetMetalFillet,
            Self::Chamfer => FeatureClass::SheetMetalChamfer,
        }
    }
}

/// Persistent choice of one child of a sheet split. An entry alone selects
/// the retained panel. Use `Design::sheet_target` for a body picked in the scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SheetTarget {
    feature: EntryKey,
    key: Option<BodyKey>,
}
impl From<EntryKey> for SheetTarget {
    fn from(feature: EntryKey) -> Self {
        Self { feature, key: None }
    }
}
/// Position on an outline of the stationary skin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum RipEnd {
    /// A vertex on the perimeter.
    Vertex(usize),
    /// Offset from an edge's topological start.
    Edge(usize),
}

/// Geometry selected for a rip.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum RipKind {
    /// Remove a complete wall or bend.
    Face(usize),
    /// Open a clearance along a tangent bend edge.
    Along(usize),
    /// Cut a straight slot from one boundary point to another.
    Between(RipEnd, RipEnd),
}
const OFFSET_ONE: &str = "OffsetOne";
const OFFSET_TWO: &str = "OffsetTwo";
const OFFSET: &str = "Offset";
const GAP: &str = "Gap";
const OVERLAP: &str = "Overlap";
const SETBACK: &str = "Setback";
const K_FACTOR: &str = "KFactor";
const GAUGE: &str = "Thickness";
const RADIUS: &str = "BendRadius";
/// Local dimensions that take precedence over a flange's stock rule.
#[derive(Clone, Copy, Default, Debug)]
pub struct FlangeOverrides<'a> {
    /// Inside radius expression for this operation alone.
    pub bend_radius: Option<&'a str>,
    /// Relief at the ends of edge bends.
    pub bend_relief: Option<BendRelief<'a>>,
}
/// End cut for a partial-width wall.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReliefForm {
    /// Rectangular slot.
    Straight,
    /// Split along the free edge.
    Tear,
    /// Slot with a semicircular end.
    Round,
}
/// Local relief geometry and its independent length expressions.
#[derive(Clone, Copy, Debug)]
pub struct BendRelief<'a> {
    /// Shape of the cut.
    pub shape: ReliefForm,
    /// Width across the cut.
    pub width: Option<&'a str>,
    /// Length along the stock.
    pub depth: Option<&'a str>,
    /// Remaining material.
    pub remnant: Option<&'a str>,
}
const RELIEF_FIELDS: [&str; 3] = ["BendWidth", "BendDepth", "BendRemnant"];
impl<'a> BendRelief<'a> {
    fn dimensions(self) -> DesignResult<Vec<(&'static str, &'a str)>> {
        if self.shape == ReliefForm::Tear {
            return Ok(vec![]);
        }
        RELIEF_FIELDS
            .into_iter()
            .zip([self.width, self.depth, self.remnant])
            .map(|(role, v)| {
                let expr = v.ok_or_else(|| bad(format!("enter {role}")))?;
                Ok((role, expr))
            })
            .collect()
    }
}
const LOCAL_RADIUS: &str = "BendRadiusOverride";

fn override_radius(values: &[(String, f64)]) -> Option<f64> {
    values
        .iter()
        .find(|(role, _)| role == LOCAL_RADIUS)
        .map(|(_, v)| *v)
}
/// The extent along an edge, with dimensions provided as model expressions.
#[derive(Clone, Copy, Debug)]
pub enum EdgeSpan<'a> {
    /// Follow the entire edge.
    Full,
    /// Span this width about the middle.
    Symmetric(&'a str),
    /// Extend by two independent distances either side of centre.
    TwoSided(&'a str, &'a str),
    /// Offsets measured from the ends of the edge.
    Offsets(&'a str, &'a str),
}

/// Per-edge width mode stored separately from the editable lengths.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum WidthMode {
    /// Full length.
    Full,
    /// Centered width.
    Symmetric,
    /// Unequal distances from the middle.
    TwoSided,
    /// Two end offsets.
    Offsets,
}

/// Shared placement of the walls in a single flange.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct WallPlacement {
    /// Flange height datum, in API enumeration order.
    pub datum: i32,
    /// Bend placement relative to the free side face.
    pub bend: i32,
    /// Trim neighboring walls together.
    pub miter: bool,
    /// Reverse the selected direction.
    pub flipped: bool,
    /// Local relief form, or the stock rule when absent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub relief: Option<ReliefForm>,
}
impl Default for WallPlacement {
    fn default() -> Self {
        Self {
            datum: FlangeHeightDatumTypes::OuterFaces as i32,
            bend: BendPositionTypes::StartEdge as i32,
            miter: true,
            flipped: false,
            relief: None,
        }
    }
}
impl WallPlacement {
    fn configure(self, input: &mut cw_sheetmetal::flanges::EdgeFlangeInput) -> DesignResult<()> {
        let height = match self.datum {
            0 => FlangeHeightDatumTypes::InnerFaces,
            1 => FlangeHeightDatumTypes::OuterFaces,
            2 => FlangeHeightDatumTypes::TangentToBend,
            _ => return Err(bad("unknown height datum")),
        };
        let bend = match self.bend {
            0 => BendPositionTypes::Legacy,
            1 => BendPositionTypes::Outside,
            2 => BendPositionTypes::Inside,
            3 => BendPositionTypes::StartEdge,
            4 => BendPositionTypes::TangentToSide,
            _ => return Err(bad("unknown bend position")),
        };
        input.set_height_datum_type(height);
        input.set_bend_position_type(bend);
        input.set_is_mitered_corners(self.miter);
        input.set_is_flipped(self.flipped);
        Ok(())
    }
}
fn span_role(i: usize, end: usize) -> String {
    format!("Edge{}Distance{}", i + 1, end + 1)
}
const HEIGHT_TWO: &str = "HeightTwo";
const HEIGHT: &str = "Height";
const ANGLE: &str = "BendAngle";
fn bad(message: impl std::fmt::Display) -> DesignError {
    DesignError::bad_call(message.to_string())
}
fn value(values: &[(String, f64)], name: &str) -> DesignResult<f64> {
    values
        .iter()
        .find(|(k, v)| k == name && v.is_finite())
        .map(|(_, v)| *v)
        .ok_or_else(|| bad("invalid flange dimension"))
}

impl SheetSide {
    fn orientation(self) -> FlangeOrientations {
        match self {
            Self::Positive => FlangeOrientations::SideOne,
            Self::Negative => FlangeOrientations::SideTwo,
            Self::Centered => FlangeOrientations::Centered,
        }
    }
}
fn contour_profile(plane: &SketchPlane, segments: &[PathSegment]) -> DesignResult<ProfileGeometry> {
    let mut points: Vec<Point3> = vec![];
    for seg in segments {
        if seg.line_axis().is_none() {
            return Err(bad("select straight sketch segments"));
        }
        let (a, b) = seg.endpoints();
        let near = |x: Point3, y: Point3| x.distance_to(y) < 1e-7;
        if points.is_empty() {
            points.extend([a, b]);
            continue;
        }
        if points.len() == 2 && (near(points[0], a) || near(points[0], b)) {
            points.reverse()
        }
        let end = *points.last().ok_or_else(|| bad("missing path"))?;
        let next = if near(a, end) {
            b
        } else if near(b, end) {
            a
        } else {
            return Err(bad("select a connected path in order"));
        };
        if points.iter().any(|&v| near(v, next)) {
            return Err(bad("a contour flange requires an open path"));
        }
        points.push(next)
    }
    let [x, y, z] = plane.normal();
    Ok(ProfileGeometry {
        normal: Vector3::new(x, y, z),
        origin: Point3::new(plane.origin[0], plane.origin[1], plane.origin[2]),
        shape: ProfileShape::Polygon {
            points,
            closed: false,
        },
    })
}

/// Default dimensions copied when creating a new sheet.
#[derive(Clone, Debug)]
pub struct SheetDefaults {
    /// Name of the source rule.
    pub name: String,
    /// Sheet thickness in cm.
    pub thickness: f64,
    /// Inner radius in cm.
    pub radius: f64,
    /// Neutral-axis depth as a fraction of thickness.
    pub k_factor: f64,
    /// Clearance between adjacent walls in cm.
    pub gap: f64,
}
impl SheetDefaults {
    pub(crate) fn change(&self, updated: &Self, role: &str) -> Option<(f64, f64)> {
        match role {
            GAUGE => Some((self.thickness, updated.thickness)),
            RADIUS => Some((self.radius, updated.radius)),
            K_FACTOR => Some((self.k_factor, updated.k_factor)),
            _ => None,
        }
    }
    pub(crate) fn from_template(rule: &SheetMetalRule) -> DesignResult<Self> {
        Ok(Self {
            name: rule.name(),
            thickness: rule.thickness().value().map_err(bad)?,
            radius: rule.bend_radius().value().map_err(bad)?,
            k_factor: rule.k_factor(),
            gap: rule.gap().value().map_err(bad)?,
        })
    }
}
pub(crate) fn rule_name(spec: &FeatureGeometry) -> Option<&str> {
    match spec {
        FeatureGeometry::BaseFlange { rule, .. }
        | FeatureGeometry::ContourFlange { rule, .. }
        | FeatureGeometry::LoftedFlange { rule, .. } => rule.as_deref(),
        _ => None,
    }
}
fn template(name: Option<&str>) -> DesignResult<SheetMetalRule> {
    let library = SheetMetalRules::library();
    name.and_then(|n| library.item_by_name(n))
        .or_else(|| library.default_rule())
        .or_else(|| library.item(0))
        .ok_or_else(|| bad("missing sheet metal rule"))
}

/// One independent sheet, including its material rule and the live bend graph.
pub(crate) struct Folded {
    features: FlangeFeatures,
    hems: HemFeatures,
    folds: FoldFeatures,
    lofts: LoftedFlangeFeatures,
    rounds: SheetMetalFilletFeatures,
    bevels: SheetMetalChamferFeatures,
    closures: CornerClosureFeatures,
    joins: JoinByBendFeatures,
    rule: SheetMetalRule,
    // Replay steps hold weak references to the unfold records. Keep both
    // collections alive after pairing, including across later recomputes.
    unfolds: UnfoldFeatures,
    refolds: RefoldFeatures,
}
impl Folded {
    fn with_rule(
        spec: &FeatureGeometry,
        definitions: Option<&str>,
        values: &[(String, f64)],
    ) -> DesignResult<SheetMetalRule> {
        let thickness = value(values, GAUGE)?;
        let radius = value(values, RADIUS)?;
        if thickness <= 0. || radius < 0. {
            return Err(bad("invalid sheet thickness or bend radius"));
        }
        let (FeatureGeometry::BaseFlange { rule, .. }
        | FeatureGeometry::ContourFlange { rule, .. }
        | FeatureGeometry::LoftedFlange { rule, .. }) = spec
        else {
            return Err(bad("missing sheet profile"));
        };
        let stored = definitions
            .map(|s| SheetMetalRules::restore_design("Sheet", s))
            .transpose()
            .map_err(bad)?;
        let template = match stored
            .as_ref()
            .and_then(|book| book.item_by_name(rule.as_deref()?))
        {
            Some(custom) => custom,
            None => template(rule.as_deref())?,
        };
        let rules = SheetMetalRules::design("Sheet");
        let rule = rules.add_by_copy(&template, "Sheet").map_err(bad)?;
        rule.thickness().set_value(thickness).map_err(bad)?;
        rule.bend_radius().set_value(radius).map_err(bad)?;
        // Older history records predate the editable K factor.
        if values.iter().any(|(name, _)| name == K_FACTOR) {
            rule.set_k_factor(value(values, K_FACTOR)?).map_err(bad)?;
        }
        Ok(rule)
    }

    pub(crate) fn start(
        spec: &FeatureGeometry,
        definitions: Option<&str>,
        sketch_input: &dyn Fn(u64) -> Option<(SketchPlane, Vec<SketchProfile>)>,
        values: &[(String, f64)],
        path: &PathLookup<'_>,
    ) -> DesignResult<Self> {
        let rule = Self::with_rule(spec, definitions, values)?;
        let mut sheet = Self::new(rule, FlangeFeatures::new());
        let mut component = Component::new();
        let frame = |key| sketch_input(key).ok_or_else(|| bad("missing sheet profile sketch"));
        let profile = |i: usize, regions: Vec<SketchProfile>| {
            regions
                .into_iter()
                .nth(i)
                .ok_or_else(|| bad("missing sheet profile"))
        };
        let chain = |key: u64, indices: &[usize]| {
            let (plane, _) = frame(key)?;
            let refs = indices.iter().map(|&i| (key, i)).collect::<Vec<_>>();
            let segments = path(key, &refs).ok_or_else(|| bad("missing contour curve"))?;
            contour_profile(&plane, &segments)
        };
        let input = match spec {
            FeatureGeometry::LoftedFlange {
                sections,
                forming,
                side,
                ..
            } => {
                let mut resolve = |(key, section): &(u64, SheetSection)| {
                    let shape = match section {
                        SheetSection::Chain(indices) => chain(*key, indices)?,
                        SheetSection::Profile(i) => {
                            let (plane, regions) = frame(*key)?;
                            let region = profile(*i, regions)?;
                            if !region.voids.is_empty() {
                                return Err(bad("select a single boundary for each loft section"));
                            }
                            crate::feature_bridge::profile_geometry(&plane, &region.outer)
                        }
                    };
                    Ok(component.add_profile(shape))
                };
                let a = resolve(&sections[0])?;
                let b = resolve(&sections[1])?;
                let mut loft = sheet.lofts.create_input(&component, a, b).map_err(bad)?;
                loft.set_orientation(side.orientation());
                if let Some(role) = forming.role() {
                    let control = Some(ValueInput::Real(value(values, role)?));
                    match forming {
                        LoftForm::Count => loft.set_facet_control_by_facet_number(control),
                        LoftForm::Angle => loft.set_facet_control_by_facet_angle(control),
                        LoftForm::Distance => loft.set_facet_control_by_facet_distance(control),
                        LoftForm::Chord => loft.set_facet_control_by_chord_tolerance(control),
                        LoftForm::Die => unreachable!(),
                    }
                    .map_err(bad)?;
                } else {
                    loft.set_forming_type(LoftedFlangeFormingTypes::DieForm);
                }
                sheet.lofts.add(loft).map_err(bad)?;
                sheet.body()?;
                return Ok(sheet);
            }
            FeatureGeometry::BaseFlange {
                sketch,
                profile: index,
                side,
                ..
            } => {
                let (plane, regions) = frame(*sketch)?;
                let region = profile(*index, regions)?;
                let section = component.add_profile(crate::feature_bridge::profile_geometry(
                    &plane,
                    &region.outer,
                ));
                let mut input = sheet
                    .features
                    .create_base_flange_input(&component, vec![section])
                    .map_err(bad)?;
                let holes: Vec<_> = region
                    .voids
                    .iter()
                    .map(|boundary| {
                        component
                            .add_profile(crate::feature_bridge::profile_geometry(&plane, boundary))
                    })
                    .collect();
                input.set_inner_loops(&component, &holes).map_err(bad)?;
                input.set_orientation(side.orientation());
                FlangeFeatureInput::Base(input)
            }
            FeatureGeometry::ContourFlange {
                sketch,
                chain: indices,
                symmetric,
                side,
                ..
            } => {
                let contour = chain(*sketch, indices)?;
                let section = component.add_profile(contour);
                let span = value(values, HEIGHT)?;
                if span.abs() < 1e-9 {
                    return Err(bad("enter a nonzero extrusion distance"));
                }
                let mut input = sheet
                    .features
                    .create_contour_flange_input(&component, vec![section], ValueInput::Real(span))
                    .map_err(bad)?;
                input.set_orientation(side.orientation());
                if values.iter().any(|(r, _)| r == HEIGHT_TWO) {
                    input.set_two_sides_direction(
                        ValueInput::Real(span),
                        ValueInput::Real(value(values, HEIGHT_TWO)?),
                    );
                } else if *symmetric {
                    input.set_symmetric_direction(ValueInput::Real(span));
                }
                if let Some(radius) = override_radius(values) {
                    input
                        .bend_radius_override_mut()
                        .set_override(Some(ValueInput::Real(radius)))
                        .map_err(bad)?;
                }
                FlangeFeatureInput::Contour(input)
            }
            _ => return Err(bad("expected a sheet profile")),
        };
        sheet.features.add(input).map_err(bad)?;
        sheet.body()?;
        Ok(sheet)
    }
    fn new(rule: SheetMetalRule, mut features: FlangeFeatures) -> Self {
        features.set_active_rule(Some(rule.clone()));
        let mut hems = HemFeatures::with_timeline(&features.timeline());
        hems.set_active_rule(Some(rule.clone()));
        let mut folds = FoldFeatures::with_timeline(&features.timeline());
        folds.set_active_rule(Some(rule.clone()));
        let mut closures = CornerClosureFeatures::with_timeline(&features.timeline());
        closures.set_active_rule(Some(rule.clone()));
        let mut lofts = LoftedFlangeFeatures::with_timeline(&features.timeline());
        lofts.set_active_rule(Some(rule.clone()));
        let mut joins = JoinByBendFeatures::with_timeline(&features.timeline());
        joins.set_active_rule(Some(rule.clone()));
        Self {
            joins,
            lofts,
            closures,
            folds,
            rounds: SheetMetalFilletFeatures::with_timeline(&features.timeline()),
            bevels: SheetMetalChamferFeatures::with_timeline(&features.timeline()),
            unfolds: UnfoldFeatures::with_timeline(&features.timeline()),
            refolds: RefoldFeatures::with_timeline(&features.timeline()),
            features,
            hems,
            rule,
        }
    }

    pub(crate) fn join(
        &self,
        other: &Self,
        edges: [usize; 2],
        params: &[(String, f64)],
    ) -> DesignResult<Self> {
        let first = self.body()?;
        let second = other.body()?;
        if (first.thickness() - second.thickness()).abs() > 1e-7 {
            return Err(bad("select sheets of equal thickness"));
        }
        let timeline = Timeline::from_sheet(first).map_err(bad)?;
        timeline.add_sheet(second).map_err(bad)?;
        let mut combined = Self::new(self.rule.clone(), FlangeFeatures::with_timeline(&timeline));
        let bodies = timeline.bodies();
        let mut input = combined
            .joins
            .create_join_by_bend_feature_input(
                bodies[0].edges().get(edges[0]).copied(),
                bodies[1].edges().get(edges[1]).copied(),
            )
            .map_err(bad)?;
        input
            .bend_radius_override_mut()
            .set_override(Some(ValueInput::Real(value(params, RADIUS)?)))
            .map_err(bad)?;
        combined.joins.add(input).map_err(bad)?;
        if timeline.bodies().len() != 1 {
            return Err(bad("the bend must connect both panels"));
        }
        Ok(combined)
    }

    fn rip(&mut self, cut: RipKind, params: &[(String, f64)]) -> DesignResult<Vec<Self>> {
        let original = self.body()?;
        let timeline = self.features.timeline();
        let existing = timeline
            .bodies()
            .iter()
            .map(SheetBody::key)
            .collect::<std::collections::BTreeSet<_>>();
        let mut rips = RipFeatures::with_timeline(&timeline);
        let mut input = rips.create_rip_feature_input();
        let gap = || value(params, GAP).map(|v| Some(ValueInput::Real(v)));
        let endpoint = |point: RipEnd, role: &str| -> DesignResult<_> {
            match point {
                RipEnd::Vertex(i) => {
                    let vertex = original
                        .vertices()
                        .get(i)
                        .copied()
                        .ok_or_else(|| bad("missing rip vertex"))?;
                    Ok((Some(RipPointEntity::Vertex(vertex)), None))
                }
                RipEnd::Edge(i) => {
                    let edge = original
                        .edges()
                        .get(i)
                        .copied()
                        .ok_or_else(|| bad("missing rip edge"))?;
                    Ok((
                        Some(RipPointEntity::Edge(edge)),
                        Some(ValueInput::Real(value(params, role)?)),
                    ))
                }
            }
        };
        match cut {
            RipKind::Face(face) => input.set_by_face(original.faces().get(face).copied()),
            RipKind::Along(edge) => {
                input.set_along_edge(original.edges().get(edge).copied(), gap()?)
            }
            RipKind::Between(a, b) => {
                let (one, start) = endpoint(a, OFFSET_ONE)?;
                let (two, end) = endpoint(b, OFFSET_TWO)?;
                input.set_between_points(one, two, gap()?, start, end)
            }
        }
        .map_err(bad)?;
        rips.add(input).map_err(bad)?;
        // Retain the original panel's history. Each new output starts its
        // own branch. A later cut of the retained sheet must not re-emit a
        // sibling already handed to the design by an earlier rip.
        timeline
            .bodies()
            .into_iter()
            .filter(|part| !existing.contains(&part.key()))
            .map(|body| {
                let detached = Timeline::from_sheet(body).map_err(bad)?;
                Ok(Self::new(
                    self.rule.clone(),
                    FlangeFeatures::with_timeline(&detached),
                ))
            })
            .collect()
    }
    fn body(&self) -> DesignResult<SheetBody> {
        self.features
            .timeline()
            .bodies()
            .into_iter()
            .min_by_key(SheetBody::key)
            .ok_or_else(|| bad("the sheet could not be formed"))
    }
    pub(crate) fn shape(&self) -> Option<BRepBody> {
        crate::geometry::copy_body(self.body().ok()?.brep())
    }
    pub(crate) fn apply(
        &mut self,
        spec: &FeatureGeometry,
        params: &[(String, f64)],
        path: &PathLookup<'_>,
    ) -> DesignResult<Vec<Self>> {
        if let FeatureGeometry::SheetRip { cut, .. } = spec {
            return self.rip(*cut, params);
        }
        self.form(spec, params, path)?;
        Ok(Vec::new())
    }

    fn form(
        &mut self,
        spec: &FeatureGeometry,
        params: &[(String, f64)],
        path: &PathLookup<'_>,
    ) -> DesignResult<()> {
        match spec {
            FeatureGeometry::CornerClosure { edges, overlap, .. } => {
                let picked = self.pick_edges(edges)?;
                let mut input = self
                    .closures
                    .create_corner_closure_feature_input(Some(picked[0]), Some(picked[1]))
                    .map_err(bad)?;
                input
                    .set_gap(Some(ValueInput::Real(value(params, GAP)?)))
                    .map_err(bad)?;
                if let Some(reverse) = overlap {
                    input
                        .set_to_overlap_alignment_type(
                            Some(ValueInput::Real(value(params, OVERLAP)?)),
                            *reverse,
                        )
                        .map_err(bad)?;
                }
                self.closures.add(input).map_err(bad)?;
                Ok(())
            }
            FeatureGeometry::SheetCorners { edges, kind, .. } => {
                let chosen = self.pick_edges(edges)?;
                let size = ValueInput::Real(value(params, kind.role())?);
                match kind {
                    CornerTreatment::Fillet => {
                        let input = self.rounds.create_input();
                        input.edge_set_inputs().add(chosen, size);
                        self.rounds.add(&input).map_err(bad)?;
                    }
                    CornerTreatment::Chamfer => {
                        let input = self.bevels.create_input();
                        input.edge_set_inputs().add(chosen, size);
                        self.bevels.add(&input).map_err(bad)?;
                    }
                }
                Ok(())
            }
            FeatureGeometry::Unfold {
                stationary, bends, ..
            } => {
                let faces = self.body()?.faces();
                let pick = |index: &usize| {
                    faces
                        .get(*index)
                        .copied()
                        .ok_or_else(|| bad("missing sheet face"))
                };
                let mut input = self
                    .unfolds
                    .create_input(Some(pick(stationary)?))
                    .map_err(bad)?;
                if bends.is_empty() {
                    input.set_is_unfold_all_bends(true);
                } else {
                    input
                        .set_bend_faces(bends.iter().map(pick).collect::<DesignResult<_>>()?)
                        .map_err(bad)?;
                }
                self.unfolds.add(input).map_err(bad)?;
                Ok(())
            }
            FeatureGeometry::Refold { .. } => {
                let previous = (0..self.unfolds.count())
                    .rev()
                    .filter_map(|i| self.unfolds.item(i))
                    .find(|op| op.refold_feature_id().is_none())
                    .ok_or_else(|| bad("no open unfold on this sheet"))?;
                let input = self.refolds.create_input(Some(&previous)).map_err(bad)?;
                self.refolds.add(input).map_err(bad)?;
                Ok(())
            }
            FeatureGeometry::SheetBend {
                sketch,
                line,
                face,
                mode,
                ..
            } => {
                let segments =
                    path(*sketch, &[(*sketch, *line)]).ok_or_else(|| bad("missing bend line"))?;
                let [segment] = segments.as_slice() else {
                    return Err(bad("select one bend line"));
                };
                if segment.line_axis().is_none() {
                    return Err(bad("the bend line must be straight"));
                }
                let (start, end) = segment.endpoints();
                let line = FoldSketchLine::new(start, end);
                let face = self
                    .body()?
                    .faces()
                    .get(*face)
                    .copied()
                    .ok_or_else(|| bad("missing stationary face"))?;
                let angle = value(params, ANGLE)?;
                let timeline = self.features.timeline();
                let position = match mode {
                    BendMode::Start => FoldBendLinePositionTypes::Start,
                    BendMode::Center => FoldBendLinePositionTypes::Center,
                    BendMode::End => FoldBendLinePositionTypes::End,
                    BendMode::Jog => {
                        let mut jog = Jog::new(face, line, self.rule.clone());
                        jog.angle = angle;
                        jog.offset = value(params, OFFSET)?;
                        jog.add_to(&timeline).map_err(bad)?;
                        return Ok(());
                    }
                };
                let input = self
                    .folds
                    .create_fold_feature_input(Some(face))
                    .map_err(bad)?;
                input
                    .bend_lines()
                    .add(Some(line), Some(ValueInput::Real(angle)), position, true)
                    .map_err(bad)?;
                self.folds.add(input).map_err(bad)?;
                Ok(())
            }
            FeatureGeometry::DetailedFlange {
                edges,
                modes,
                placement,
                ..
            } => self.bend(edges, modes, *placement, params),
            FeatureGeometry::EdgeFlange { edges, flipped, .. } => self.bend(
                edges,
                &vec![WidthMode::Full; edges.len()],
                WallPlacement {
                    flipped: *flipped,
                    ..Default::default()
                },
                params,
            ),
            FeatureGeometry::Hem {
                edge,
                style,
                flipped,
                tangent,
                ..
            } => self.hem(*edge, *style, *flipped, *tangent, params),
            _ => Err(bad("expected a sheet metal operation")),
        }
    }

    fn hem(
        &mut self,
        edge: usize,
        style: HemStyle,
        flipped: bool,
        tangent: bool,
        values: &[(String, f64)],
    ) -> DesignResult<()> {
        let e = Some(
            *self
                .body()?
                .edges()
                .get(edge)
                .ok_or_else(|| bad("missing hem edge"))?,
        );
        let anchor = if tangent {
            BendPositionTypes::TangentToSide
        } else {
            BendPositionTypes::StartEdge
        };
        let get = |k| value(values, k).map(|x| Some(ValueInput::Real(x)));
        let mut input = self.hems.create_hem_feature_input();
        let valid = match style {
            HemStyle::Flat => input.set_flat_hem(e, get(HEIGHT)?, flipped, anchor),
            HemStyle::Open => input.set_open_hem(e, get(HEIGHT)?, get(GAP)?, flipped, anchor),
            HemStyle::Rolled => input.set_rolled_hem(e, get(RADIUS)?, get(ANGLE)?, flipped, anchor),
            HemStyle::Teardrop => {
                input.set_teardrop_hem(e, get(RADIUS)?, get(HEIGHT)?, get(GAP)?, flipped, anchor)
            }
            HemStyle::Rope => {
                input.set_rope_hem(e, get(HEIGHT)?, get(GAP)?, get(RADIUS)?, flipped, anchor)
            }
            HemStyle::Double => {
                input.set_double_hem(e, get(GAP)?, get(HEIGHT)?, get(SETBACK)?, flipped, anchor)
            }
        }
        .map_err(bad)?;
        if !valid {
            return Err(bad("invalid hem definition"));
        }
        self.hems.add(input).map_err(bad)?;
        self.body()?;
        Ok(())
    }

    fn pick_edges(&self, edges: &[usize]) -> DesignResult<Vec<cw_sheetmetal::body::EdgeRef>> {
        let body = self.body()?;
        let available = body.edges();
        edges
            .iter()
            .map(|&i| {
                available
                    .get(i)
                    .copied()
                    .ok_or_else(|| bad("the sheet edge no longer exists"))
            })
            .collect()
    }
    fn bend(
        &mut self,
        edges: &[usize],
        modes: &[WidthMode],
        placement: WallPlacement,
        values: &[(String, f64)],
    ) -> DesignResult<()> {
        let picked = self.pick_edges(edges)?;
        let height = value(values, HEIGHT)?;
        let angle = value(values, ANGLE)?;
        if height <= 0. || picked.is_empty() {
            return Err(bad("select a flange edge and positive height"));
        }
        let mut request = self
            .features
            .create_edge_flange_input(Vec::new(), Some(ValueInput::Real(height)));
        if picked.len() != modes.len() {
            return Err(bad("incomplete flange widths"));
        }
        for (i, (edge, mode)) in picked.into_iter().zip(modes).enumerate() {
            let length = |k| value(values, &span_role(i, k)).map(ValueInput::Real);
            let _ = match mode {
                WidthMode::Full => request.add_full_length_edge(edge),
                WidthMode::Symmetric => request.add_symmetric_edge(edge, length(0)?),
                WidthMode::TwoSided => request.add_two_sided_edge(edge, length(0)?, length(1)?),
                WidthMode::Offsets => request.add_two_offsets_edge(edge, length(0)?, length(1)?),
            };
        }
        request.set_angle(ValueInput::Real(angle));
        placement.configure(&mut request)?;
        if let Some(form) = placement.relief {
            use cw_sheetmetal::enums::BendReliefShapes as Shape;
            let shape = match form {
                ReliefForm::Tear => Shape::Tear,
                ReliefForm::Round => Shape::Round,
                ReliefForm::Straight => Shape::Straight,
            };
            let slots = RELIEF_FIELDS.map(|name| {
                values
                    .iter()
                    .find(|(k, _)| k == name)
                    .map(|(_, v)| ValueInput::Real(*v))
            });
            let [width, depth, remnant] = slots;
            request
                .bend_relief_override_mut()
                .set_override(shape, width, depth, remnant)
                .map_err(bad)?;
        }
        if let Some(radius) = override_radius(values) {
            request
                .bend_radius_override_mut()
                .set_override(Some(ValueInput::Real(radius)))
                .map_err(bad)?;
        }
        self.features
            .add(FlangeFeatureInput::Edge(request))
            .map_err(bad)?;
        self.body()?;
        Ok(())
    }
    fn unfold(&self, face: Option<usize>) -> DesignResult<FlatPattern> {
        let sheet = self.body()?;
        let anchor = match face {
            Some(i) => sheet.faces().get(i).copied(),
            None => sheet.largest_face(),
        };
        let mut product = ComponentFlatPattern::with_timeline(&self.features.timeline());
        product.create_flat_pattern(anchor).cloned().map_err(bad)
    }
}

pub(crate) fn same_flange_inputs(before: &FeatureGeometry, after: &FeatureGeometry) -> bool {
    use FeatureGeometry as Shape;
    let mut comparable = before.clone();
    match (&mut comparable, after) {
        (Shape::BaseFlange { side, .. }, Shape::BaseFlange { side: s, .. })
        | (Shape::ContourFlange { side, .. }, Shape::ContourFlange { side: s, .. }) => *side = *s,
        (Shape::DetailedFlange { placement, .. }, Shape::DetailedFlange { placement: p, .. }) => {
            *placement = *p
        }
        (
            Shape::EdgeFlange {
                source,
                body,
                edges,
                ..
            },
            Shape::DetailedFlange { placement, .. },
        ) => {
            comparable = Shape::DetailedFlange {
                source: *source,
                body: *body,
                modes: vec![WidthMode::Full; edges.len()],
                edges: edges.clone(),
                placement: *placement,
            };
        }
        _ => return false,
    }
    // The place of the sheet's body may have moved since.
    let mut after = after.clone();
    for (now, then) in (after.body_slots_mut().into_iter()).zip(comparable.body_slots_mut()) {
        *now = *then;
    }
    comparable == after
}

impl Design {
    /// Set a local bend radius, or clear it to inherit the material rule again.
    /// Other dimensions retain their parameter keys, expressions and dependants.
    ///
    /// # Errors
    /// Invalid feature, incompatible units or unformable section.
    pub fn set_flange_radius_override(
        &mut self,
        feature: EntryKey,
        radius: Option<&str>,
    ) -> DesignResult<()> {
        self.edit_flange_overrides(feature, |_, fields| {
            fields.retain(|(role, _)| role != LOCAL_RADIUS);
            if let Some(text) = radius {
                fields.push((LOCAL_RADIUS.into(), text.to_owned()));
            }
            Ok(())
        })
    }
    /// Update the form and dimensions of a local edge relief in one timeline edit.
    ///
    /// # Errors
    /// Invalid wall, incompatible expression, incomplete dimensions or impossible relief.
    pub fn set_flange_relief_override(
        &mut self,
        feature: EntryKey,
        relief: Option<BendRelief<'_>>,
    ) -> DesignResult<()> {
        self.edit_flange_overrides(feature, |spec, fields| {
            if let FeatureGeometry::EdgeFlange {
                source,
                body,
                edges,
                flipped,
            } = spec
            {
                *spec = FeatureGeometry::DetailedFlange {
                    source: *source,
                    body: *body,
                    modes: vec![WidthMode::Full; edges.len()],
                    edges: edges.clone(),
                    placement: WallPlacement {
                        flipped: *flipped,
                        ..Default::default()
                    },
                };
            }
            let FeatureGeometry::DetailedFlange { placement, .. } = spec else {
                return Err(bad("select an edge flange"));
            };
            placement.relief = relief.map(|r| r.shape);
            fields.retain(|(role, _)| !RELIEF_FIELDS.contains(&role.as_str()));
            if let Some(relief) = relief {
                for (role, expr) in relief.dimensions()? {
                    fields.push((role.into(), expr.into()));
                }
            }
            Ok(())
        })
    }

    fn edit_flange_overrides(
        &mut self,
        feature: EntryKey,
        edit: impl FnOnce(&mut FeatureGeometry, &mut Vec<(String, String)>) -> DesignResult<()>,
    ) -> DesignResult<()> {
        api(|| {
            let entry = self.entry_index(feature)?;
            let mut spec = self
                .feature_geometry(feature)?
                .ok_or_else(|| bad("missing flange"))?;
            let mut dimensions = Vec::new();
            for p in self.entry_parameters(feature) {
                let role = self
                    .parameter_role(p)?
                    .ok_or_else(|| bad("missing flange dimension"))?;
                dimensions.push((role, self.parameter_expression(p)?));
            }
            edit(&mut spec, &mut dimensions)?;
            let values = dimensions
                .iter()
                .map(|(role, s)| {
                    let n = self.evaluate_expression(s, cw_features::role_units(role))?;
                    Ok((role.clone(), n))
                })
                .collect::<DesignResult<Vec<_>>>()?;
            if matches!(spec, FeatureGeometry::ContourFlange { .. }) {
                self.sheet_start(&spec, &values)?;
            } else if let Some((source, slot)) = spec.sheet_input()
                && matches!(
                    spec,
                    FeatureGeometry::EdgeFlange { .. } | FeatureGeometry::DetailedFlange { .. }
                )
            {
                let key = self.sheet_part_before(entry, slot)?;
                self.folded_part(source, Some(key))?
                    .apply(&spec, &values, &|_, refs| self.state.path_segments(refs))?;
            } else {
                return Err(bad("select a contour or edge flange"));
            }
            self.commit(
                "flange rule overrides",
                true,
                vec![Op::SetSheetOperation {
                    entry,
                    spec,
                    dimensions: Some(dimensions),
                }],
            )
        })
    }
    /// Change which side of a live flange section receives the material.
    ///
    /// # Errors
    /// Deleted, invalid or non-profile seed or an impossible bend section.
    pub fn set_flange_orientation(
        &mut self,
        feature: EntryKey,
        orientation: SheetSide,
    ) -> DesignResult<()> {
        api(|| {
            let i = self.entry_index(feature)?;
            let mut spec = self
                .feature_geometry(feature)?
                .ok_or_else(|| bad("deleted flange"))?;
            match &mut spec {
                FeatureGeometry::BaseFlange { side, .. }
                | FeatureGeometry::ContourFlange { side, .. } => *side = orientation,
                _ => return Err(bad("expected a base or contour flange")),
            }
            self.sheet_start(&spec, &self.state.entry_parameters(i))?;
            self.commit(
                "flange orientation",
                true,
                vec![Op::SetFlange { entry: i, spec }],
            )
        })
    }

    /// Change the bend placement of a wall. Validate against the folded
    /// input at this step, including the appropriate half of a split.
    ///
    /// # Errors
    /// Invalid orientation, missing stock or an impossible bend.
    pub fn set_wall_placement(
        &mut self,
        feature: EntryKey,
        placement: WallPlacement,
    ) -> DesignResult<()> {
        api(|| {
            let i = self.entry_index(feature)?;
            let (source, body, edges, modes) = match self.feature_geometry(feature)? {
                Some(FeatureGeometry::EdgeFlange {
                    source,
                    body,
                    edges,
                    ..
                }) => {
                    let modes = vec![WidthMode::Full; edges.len()];
                    (source, body, edges, modes)
                }
                Some(FeatureGeometry::DetailedFlange {
                    source,
                    body,
                    edges,
                    modes,
                    ..
                }) => (source, body, edges, modes),
                _ => return Err(bad("expected an edge flange")),
            };
            let key = self.sheet_part_before(i, body)?;
            self.folded_part(source, Some(key))?.bend(
                &edges,
                &modes,
                placement,
                &self.state.entry_parameters(i),
            )?;
            let spec = FeatureGeometry::DetailedFlange {
                source,
                body,
                edges,
                modes,
                placement,
            };
            self.commit(
                "edge flange placement",
                true,
                vec![Op::SetFlange { entry: i, spec }],
            )
        })
    }
    /// Sheet presets available for local designs, in library order.
    ///
    /// # Errors
    /// A library dimension could not be evaluated.
    pub fn sheet_rule_library() -> DesignResult<Vec<SheetDefaults>> {
        Self::sheet_presets(&SheetMetalRules::library())
    }

    /// Evaluate the available dimensions of a document or profile collection.
    ///
    /// # Errors
    /// Invalid dimension in a rule.
    pub fn sheet_presets(library: &SheetMetalRules) -> DesignResult<Vec<SheetDefaults>> {
        (0..library.count())
            .filter_map(|i| library.item(i))
            .map(|r| SheetDefaults::from_template(&r))
            .collect()
    }
    /// The template for the next flange in the active component. Each new
    /// sheet owns its dimensions, so changing components cannot change a blank.
    ///
    /// # Errors
    /// Unavailable component or missing material rules.
    pub fn sheet_defaults(&self) -> DesignResult<SheetDefaults> {
        let name = self.component_sheet_metal_rule(self.active_component())?;
        if let Some(label) = &name
            && let Some((_, rule)) = self.sheet_rules()?.find(label)
        {
            return SheetDefaults::from_template(&rule);
        }
        SheetDefaults::from_template(&template(name.as_deref())?)
    }

    fn flange_inputs(&self, roles: &[&str], text: &[&str]) -> DesignResult<Vec<(String, f64)>> {
        roles
            .iter()
            .zip(text)
            .map(|(&role, s)| {
                let units = cw_features::role_units(role);
                Ok((role.to_owned(), self.evaluate_expression(s, units)?))
            })
            .collect()
    }

    fn sheet_start(
        &self,
        spec: &FeatureGeometry,
        params: &[(String, f64)],
    ) -> DesignResult<Folded> {
        let state = &self.state;
        Folded::start(
            spec,
            state.assets.sheet_rules.as_deref(),
            &|key| {
                if state.is_rolled_back(key) || state.entry(key)?.suppressed {
                    return None;
                }
                let g = state.sketches.sketches.get(&key)?;
                Some((g.frame.into(), profiles_of(&g.sketch)))
            },
            params,
            &|_, refs| state.path_segments(refs),
        )
    }

    /// Build a wall between two regions or two open paths. Facet limits can
    /// refer to user parameters and are recomputed along with both sections.
    ///
    /// # Errors
    /// Missing or incompatible sections, invalid material dimensions or an
    /// outline that cannot be formed with the requested bends.
    pub fn add_lofted_flange(
        &mut self,
        sections: [(EntryKey, SheetSection); 2],
        size: LoftedSize<'_>,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let [(a, first), (b, last)] = sections;
            let refs = [
                (self.section_sketch(a)?, first),
                (self.section_sketch(b)?, last),
            ];
            let defaults = self.sheet_defaults()?;
            let factor = defaults.k_factor.to_string();
            let mut roles = vec![GAUGE, RADIUS, K_FACTOR];
            let mut inputs = vec![size.thickness, size.radius, &factor];
            if let Some(role) = size.forming.role() {
                roles.push(role);
                inputs.push(size.limit);
            }
            let spec = FeatureGeometry::LoftedFlange {
                sections: refs,
                forming: size.forming,
                side: size.side,
                rule: Some(defaults.name),
            };
            self.sheet_start(&spec, &self.flange_inputs(&roles, &inputs)?)?;
            self.add_feature_with_geometry(FeatureClass::LoftedFlange, &roles, &inputs, spec)
        })
    }

    /// Form one open profile with the selected rule and extrusion distance.
    /// The distance applies to each side for a symmetric extent.
    ///
    /// # Errors
    /// Invalid or disconnected sketch selections, a closed path, or an invalid dimension.
    pub fn add_contour_flange(
        &mut self,
        sketch: EntryKey,
        chain: &[usize],
        size: ContourSize<'_>,
    ) -> DesignResult<EntryKey> {
        self.add_contour_span(sketch, chain, size, None)
    }

    /// Extrude an open section by a separate distance on each side of its sketch.
    ///
    /// # Errors
    /// Invalid sketch chain, dimensions or incompatible symmetric extent.
    pub fn add_contour_span(
        &mut self,
        sketch: EntryKey,
        chain: &[usize],
        size: ContourSize<'_>,
        opposite: Option<&str>,
    ) -> DesignResult<EntryKey> {
        self.form_flange(
            sketch,
            SheetSection::Chain(chain.to_vec()),
            size,
            opposite,
            false,
        )
    }

    /// Add a sheet body from a closed sketch profile. Bare lengths use the design unit.
    ///
    /// # Errors
    /// An unavailable sketch, open profile or invalid thickness or bend radius.
    pub fn add_base_flange(
        &mut self,
        sketch: EntryKey,
        profile: usize,
        thickness: &str,
        bend_radius: &str,
        side: SheetSide,
    ) -> DesignResult<EntryKey> {
        self.form_flange(
            sketch,
            SheetSection::Profile(profile),
            ContourSize {
                thickness,
                radius: bend_radius,
                height: "",
                symmetric: false,
                side,
            },
            None,
            false,
        )
    }

    /// Create a base or contour in the active component or in a new local
    /// sheet-metal occurrence. The original sketch stays in its component.
    /// A closed region only needs thickness, radius and orientation.
    ///
    /// # Errors
    /// Missing inputs, unusable section or material, or an invalid component
    /// insertion. A failed creation rolls back the whole occurrence.
    pub fn form_flange(
        &mut self,
        owner: EntryKey,
        section: SheetSection,
        size: ContourSize<'_>,
        opposite: Option<&str>,
        new_component: bool,
    ) -> DesignResult<EntryKey> {
        self.form_flange_with_overrides(
            owner,
            section,
            size,
            opposite,
            new_component,
            FlangeOverrides::default(),
        )
    }

    /// Create the flange and its local rule overrides in one timeline step.
    ///
    /// # Errors
    /// Invalid sheet selections, spans or incompatible override values.
    pub fn form_flange_with_overrides(
        &mut self,
        owner: EntryKey,
        section: SheetSection,
        size: ContourSize<'_>,
        opposite: Option<&str>,
        new_component: bool,
        overrides: FlangeOverrides<'_>,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let sketch = self.section_sketch(owner)?;
            let defaults = self.sheet_defaults()?;
            let factor = defaults.k_factor.to_string();
            let mut inputs = vec![size.thickness, size.radius];
            let mut roles = vec![GAUGE, RADIUS];
            let spec = match section {
                SheetSection::Profile(profile) => FeatureGeometry::BaseFlange {
                    sketch,
                    profile,
                    side: size.side,
                    rule: Some(defaults.name),
                },
                SheetSection::Chain(chain) => {
                    inputs.push(size.height);
                    roles.push(HEIGHT);
                    FeatureGeometry::ContourFlange {
                        sketch,
                        chain,
                        symmetric: size.symmetric,
                        side: size.side,
                        rule: Some(defaults.name),
                    }
                }
            };
            roles.push(K_FACTOR);
            inputs.push(&factor);
            if let Some(length) = opposite {
                if size.symmetric || !matches!(spec, FeatureGeometry::ContourFlange { .. }) {
                    return Err(bad("select an open contour and two independent extents"));
                }
                roles.push(HEIGHT_TWO);
                inputs.push(length);
            }
            if overrides.bend_relief.is_some() {
                return Err(bad("select an edge flange for bend relief"));
            }
            if let Some(radius) = overrides.bend_radius {
                if !matches!(spec, FeatureGeometry::ContourFlange { .. }) {
                    return Err(bad("base flanges inherit the rule radius"));
                }
                roles.push(LOCAL_RADIUS);
                inputs.push(radius);
            }
            self.sheet_start(&spec, &self.flange_inputs(&roles, &inputs)?)?;
            if !new_component {
                return self.add_feature_with_geometry(FeatureClass::Flange, &roles, &inputs, spec);
            }
            let edit = self.active_occurrence();
            self.begin_transaction("create sheet component");
            let made = (|| {
                let child = self.add_new_sheet_metal_component(
                    self.active_component(),
                    crate::types::IDENTITY,
                )?;
                self.activate_occurrence(child)?;
                if self
                    .component_sheet_metal_rule(self.active_component())?
                    .is_none()
                    && let Some(name) = rule_name(&spec)
                {
                    self.set_component_sheet_metal_rule(self.active_component(), name)?;
                }
                let result =
                    self.add_feature_with_geometry(FeatureClass::Flange, &roles, &inputs, spec)?;
                match edit {
                    Some(previous) => self.activate_occurrence(previous)?,
                    None => self.activate_root_component()?,
                };
                Ok(result)
            })();
            if made.is_ok() {
                self.commit_transaction();
            } else {
                self.abort_transaction()?;
            }
            made
        })
    }

    /// Resolve a serial stored in a definition to its current entry even when
    /// the timeline group containing it is collapsed.
    ///
    /// # Errors
    /// A deleted or suppressed upstream selection.
    pub fn flange_sketch(&self, feature: EntryKey) -> DesignResult<EntryKey> {
        api(|| {
            let spec = self
                .feature_geometry(feature)?
                .ok_or_else(|| bad("missing sheet geometry"))?;
            let (FeatureGeometry::BaseFlange { sketch, .. }
            | FeatureGeometry::ContourFlange { sketch, .. }) = spec
            else {
                return Err(bad("not a sketch flange"));
            };
            if self.state.is_rolled_back(sketch)
                || self.state.entry(sketch).is_none_or(|e| e.suppressed)
            {
                return Err(bad("missing sketch"));
            }
            Ok(self.state.entry_key(sketch))
        })
    }

    #[cfg(test)]
    fn folded_sheet(&self, index: u64) -> DesignResult<Folded> {
        self.folded_part(index, None)
    }
    fn sheet_part_before(&self, feature: u64, slot: usize) -> DesignResult<BodyKey> {
        let pos = self
            .state
            .entries
            .iter()
            .position(|e| e.index == feature)
            .ok_or_else(|| bad("missing sheet operation"))?;
        let body = self
            .state
            .history_bodies_before(pos)
            .into_iter()
            .filter(|b| b.component == self.state.entries[pos].component)
            .nth(slot)
            .ok_or_else(|| bad("missing sheet panel"))?;
        Ok(BodyKey {
            design: self.state.entry_key(feature).design,
            source: body.source,
            ordinal: body.ordinal,
        })
    }

    fn folded_part(&self, index: u64, mut key: Option<BodyKey>) -> DesignResult<Folded> {
        let mut steps = Vec::new();
        let mut id = index;
        let mut seen = std::collections::BTreeSet::new();
        let mut sheet = loop {
            if !seen.insert(id)
                || self.state.is_rolled_back(id)
                || self.state.entry(id).is_none_or(|e| e.suppressed)
            {
                return Err(bad("missing upstream flange"));
            }
            let params = self.state.entry_parameters(id);
            match self.state.feature_geometry.get(&id) {
                Some(
                    seed @ (FeatureGeometry::BaseFlange { .. }
                    | FeatureGeometry::ContourFlange { .. }
                    | FeatureGeometry::LoftedFlange { .. }),
                ) => break self.sheet_start(seed, &params)?,
                Some(op) => {
                    let (source, slot) = op
                        .sheet_input()
                        .ok_or_else(|| bad("missing sheet history"))?;
                    let part = key
                        .filter(|k| k.source() == id)
                        .map(|k| k.ordinal() as usize);
                    steps.push((id, op, params, part));
                    if matches!(
                        self.state.feature_geometry.get(&source),
                        Some(FeatureGeometry::SheetRip { .. })
                    ) {
                        key = Some(self.sheet_part_before(id, slot)?);
                    }
                    id = source;
                }
                _ => return Err(bad("expected a sheet metal feature")),
            }
        };
        for (feature, spec, values, part) in steps.into_iter().rev() {
            if let FeatureGeometry::JoinBend {
                other, mate, edges, ..
            } = spec
            {
                if self.state.item_index(*other) < 0
                    || self.state.item_index(*other) >= self.state.item_index(feature)
                {
                    return Err(bad("the other sheet must precede the bend"));
                }
                let key = self.sheet_part_before(feature, *mate)?;
                let other = self.folded_part(*other, Some(key))?;
                sheet = sheet.join(&other, *edges, &values)?;
                continue;
            }
            let siblings = sheet.apply(spec, &values, &|_, refs| self.state.path_segments(refs))?;
            if let Some(ordinal) = part {
                sheet = siblings
                    .into_iter()
                    .nth(ordinal)
                    .ok_or_else(|| bad("missing separated sheet"))?;
            }
        }
        Ok(sheet)
    }

    /// Resolve the live history and part identity of a body in the model.
    ///
    /// # Errors
    /// Missing sheet, stale topology, or an inactive component.
    pub fn sheet_target(&self, body: usize) -> DesignResult<SheetTarget> {
        let feature = self.sheet_metal_source(body)?;
        Ok(SheetTarget {
            feature,
            key: self.solid_body_keys().get(&body).copied(),
        })
    }

    /// The last flange that owns the selected body's bend history.
    ///
    /// # Errors
    /// Body is unavailable, modified by an unrelated feature or has no sheet history.
    pub fn sheet_metal_source(&self, body: usize) -> DesignResult<EntryKey> {
        api(|| {
            let key = *self
                .solid_body_keys()
                .get(&body)
                .ok_or_else(|| bad("select a sheet body"))?;
            let component = self.solid_body_components()[body];
            self.sheet_history(key, self.component_index(component)?)
        })
    }

    fn sheet_history(&self, key: BodyKey, owner: u64) -> DesignResult<EntryKey> {
        let mut source = key.source();
        let mut found = false;
        for entry in self
            .state
            .entries
            .iter()
            .take(self.state.marker)
            .filter(|e| !e.suppressed && e.component == owner)
        {
            if entry.index == source {
                found = true;
                continue;
            }
            if !found {
                continue;
            }
            if self
                .state
                .feature_geometry
                .get(&entry.index)
                .and_then(FeatureGeometry::sheet_input)
                .is_some_and(|(parent, _)| parent == source)
                && self
                    .state
                    .modified_bodies(entry.index)
                    .contains(&(key.source(), key.ordinal()))
            {
                source = entry.index;
                continue;
            }
            if self
                .state
                .modified_bodies(entry.index)
                .contains(&(key.source(), key.ordinal()))
            {
                return Err(bad("sheet topology has been changed by a solid operation"));
            }
        }
        if !found
            || !self
                .state
                .feature_geometry
                .get(&source)
                .is_some_and(|spec| {
                    matches!(
                        spec,
                        FeatureGeometry::BaseFlange { .. }
                            | FeatureGeometry::ContourFlange { .. }
                            | FeatureGeometry::LoftedFlange { .. }
                    ) || spec.sheet_input().is_some()
                })
        {
            return Err(bad("select a sheet-metal body"));
        }
        Ok(self.state.entry_key(source))
    }

    fn sheet_body_slot(&self, selection: SheetTarget) -> DesignResult<(u64, usize)> {
        let source = self.entry_index(selection.feature)?;
        let split = matches!(
            self.state.feature_geometry.get(&source),
            Some(FeatureGeometry::SheetRip { .. })
        );
        let body = self
            .solid_body_keys()
            .into_iter()
            .find(|(index, key)| {
                let matches = match selection.key {
                    Some(picked) => picked == *key,
                    None => !split || key.source() != source,
                };
                matches
                    && self
                        .sheet_metal_source(*index)
                        .is_ok_and(|e| e == selection.feature)
            })
            .map(|(slot, _)| slot)
            .ok_or_else(|| bad("select the current sheet"))?;
        Ok((source, self.local_body(body)?))
    }

    /// Bridge parallel straight edges of two separate sheets with a bend.
    /// The first panel retains its identity and material rule. Selections
    /// reference the edge indices on their respective unjoined solids.
    ///
    /// # Errors
    /// Stale sheets, incompatible gauges or edges that cannot meet at a bend.
    pub fn join_sheets(
        &mut self,
        first: (SheetTarget, usize),
        second: (SheetTarget, usize),
        radius: &str,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let (source, body) = self.sheet_body_slot(first.0)?;
            let (other, mate) = self.sheet_body_slot(second.0)?;
            if body == mate {
                return Err(bad("select edges on two different sheets"));
            }
            let edges = [first.1, second.1];
            let input = self.flange_inputs(&[RADIUS], &[radius])?;
            let stationary = self.folded_part(source, first.0.key)?;
            let moving = self.folded_part(other, second.0.key)?;
            stationary.join(&moving, edges, &input)?;
            let spec = FeatureGeometry::JoinBend {
                source,
                body,
                other,
                mate,
                edges,
            };
            self.add_feature_with_geometry(FeatureClass::JoinBend, &[RADIUS], &[radius], spec)
        })
    }

    /// Cut a face away, open a bend along its tangent or separate a sheet
    /// between two boundary locations. All lengths accept expressions. Vertex
    /// picks ignore the corresponding offset. A face rip uses no dimensions.
    ///
    /// # Errors
    /// Missing sheet, invalid picks, bad gap, or an unformable cut.
    pub fn add_sheet_rip(
        &mut self,
        source: impl Into<SheetTarget>,
        cut: RipKind,
        gap: &str,
        offsets: [&str; 2],
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let target = source.into();
            let (source, body) = self.sheet_body_slot(target)?;
            let spec = FeatureGeometry::SheetRip { source, body, cut };
            let mut roles = vec![];
            let mut inputs = vec![];
            if !matches!(cut, RipKind::Face(_)) {
                roles.push(GAP);
                inputs.push(gap);
            }
            if let RipKind::Between(a, b) = cut {
                for (point, role, offset) in
                    [(a, OFFSET_ONE, offsets[0]), (b, OFFSET_TWO, offsets[1])]
                {
                    if matches!(point, RipEnd::Edge(_)) {
                        roles.push(role);
                        inputs.push(offset);
                    }
                }
            }
            let params = self.flange_inputs(&roles, &inputs)?;
            self.folded_part(source, target.key)?.rip(cut, &params)?;
            self.add_feature_with_geometry(FeatureClass::Rip, &roles, &inputs, spec)
        })
    }

    /// Full-width edge flanges on the previous sheet feature, as one timeline edit.
    /// Edge slots use the folded body's edge order. Angles accept unit expressions.
    ///
    /// # Errors
    /// A stale or suppressed seed, invalid geometry, dimensions or bend selection.
    pub fn add_edge_flange(
        &mut self,
        source: impl Into<SheetTarget>,
        edges: &[usize],
        height: &str,
        angle: &str,
        flipped: bool,
    ) -> DesignResult<EntryKey> {
        let definitions = edges
            .iter()
            .map(|&i| (i, EdgeSpan::Full))
            .collect::<Vec<_>>();
        self.add_edge_walls(
            source,
            &definitions,
            height,
            angle,
            WallPlacement {
                flipped,
                ..Default::default()
            },
        )
    }

    /// Bend multiple selected edges with independent parametric wall spans.
    ///
    /// # Errors
    /// Suppressed stock, invalid selections or dimensions that cannot be formed.
    pub fn add_edge_walls(
        &mut self,
        source: impl Into<SheetTarget>,
        definitions: &[(usize, EdgeSpan<'_>)],
        height: &str,
        angle: &str,
        placement: WallPlacement,
    ) -> DesignResult<EntryKey> {
        self.add_edge_walls_with_overrides(
            source,
            definitions,
            height,
            angle,
            placement,
            FlangeOverrides::default(),
        )
    }

    /// Create the flange and its local rule overrides in one timeline step.
    ///
    /// # Errors
    /// Invalid sheet selections, spans or incompatible override values.
    pub fn add_edge_walls_with_overrides(
        &mut self,
        source: impl Into<SheetTarget>,
        definitions: &[(usize, EdgeSpan<'_>)],
        height: &str,
        angle: &str,
        placement: WallPlacement,
        overrides: FlangeOverrides<'_>,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let target = source.into();
            let (source, body) = self.sheet_body_slot(target)?;
            let mut sheet = self.folded_part(source, target.key)?;
            let mut fields = vec![HEIGHT.to_owned(), ANGLE.to_owned()];
            let mut inputs = vec![height, angle];
            let mut edges = Vec::new();
            let mut modes = Vec::new();
            for (i, &(edge, span)) in definitions.iter().enumerate() {
                let mut add = |slot, text| {
                    fields.push(span_role(i, slot));
                    inputs.push(text);
                };
                let mode = match span {
                    EdgeSpan::Full => WidthMode::Full,
                    EdgeSpan::Symmetric(w) => {
                        add(0, w);
                        WidthMode::Symmetric
                    }
                    EdgeSpan::TwoSided(a, b) => {
                        add(0, a);
                        add(1, b);
                        WidthMode::TwoSided
                    }
                    EdgeSpan::Offsets(a, b) => {
                        add(0, a);
                        add(1, b);
                        WidthMode::Offsets
                    }
                };
                edges.push(edge);
                modes.push(mode);
            }
            let mut placement = placement;
            placement.relief = overrides.bend_relief.map(|v| v.shape);
            if let Some(relief) = overrides.bend_relief {
                for (field, expr) in relief.dimensions()? {
                    fields.push(field.to_owned());
                    inputs.push(expr);
                }
            }
            if let Some(radius) = overrides.bend_radius {
                fields.push(LOCAL_RADIUS.to_owned());
                inputs.push(radius);
            }
            let roles = fields.iter().map(String::as_str).collect::<Vec<_>>();
            sheet.bend(
                &edges,
                &modes,
                placement,
                &self.flange_inputs(&roles, &inputs)?,
            )?;
            let geometry = if modes.iter().all(|&m| m == WidthMode::Full)
                && placement
                    == (WallPlacement {
                        flipped: placement.flipped,
                        ..Default::default()
                    }) {
                FeatureGeometry::EdgeFlange {
                    source,
                    body,
                    edges,
                    flipped: placement.flipped,
                }
            } else {
                FeatureGeometry::DetailedFlange {
                    source,
                    body,
                    edges,
                    modes,
                    placement,
                }
            };
            self.add_feature_with_geometry(FeatureClass::Flange, &roles, &inputs, geometry)
        })
    }

    /// Close the seam between two flange side edges in selection order.
    /// Pass the overlap fraction and reversal, or None for a symmetric gap.
    ///
    /// # Errors
    /// Unrelated edges, missing sheet, invalid clearance or overlap outside zero to one.
    pub fn add_corner_closure(
        &mut self,
        source: impl Into<SheetTarget>,
        edges: [usize; 2],
        gap: &str,
        overlap: Option<(&str, bool)>,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let target = source.into();
            let (source, body) = self.sheet_body_slot(target)?;
            let spec = FeatureGeometry::CornerClosure {
                source,
                body,
                edges,
                overlap: overlap.map(|(_, reverse)| reverse),
            };
            let mut roles = vec![GAP];
            let mut inputs = vec![gap];
            if let Some((fraction, _)) = overlap {
                roles.push(OVERLAP);
                inputs.push(fraction);
            }
            let values = self.flange_inputs(&roles, &inputs)?;
            self.folded_part(source, target.key)?
                .apply(&spec, &values, &|_, refs| self.state.path_segments(refs))?;
            self.add_feature_with_geometry(FeatureClass::CornerClosure, &roles, &inputs, spec)
        })
    }

    /// Round or bevel the selected corners through the sheet thickness. The
    /// size is a radius for fillets and an equal setback for chamfers.
    ///
    /// # Errors
    /// Unknown body, non-thickness edges, or a cut that crosses the next corner.
    pub fn add_sheet_corners(
        &mut self,
        source: impl Into<SheetTarget>,
        edges: &[usize],
        kind: CornerTreatment,
        size: &str,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let target = source.into();
            let (source, body) = self.sheet_body_slot(target)?;
            let spec = FeatureGeometry::SheetCorners {
                source,
                body,
                edges: edges.to_vec(),
                kind,
            };
            let roles = [kind.role()];
            let values = self.flange_inputs(&roles, &[size])?;
            self.folded_part(source, target.key)?
                .apply(&spec, &values, &|_, refs| self.state.path_segments(refs))?;
            self.add_feature_with_geometry(kind.class(), &roles, &[size], spec)
        })
    }

    /// Develop selected bend walls, or all bends for an empty selection.
    /// The stationary face stays in model coordinates.
    ///
    /// # Errors
    /// Stale sheet, missing planar anchor, or an invalid bend selection.
    pub fn add_unfold(
        &mut self,
        source: impl Into<SheetTarget>,
        stationary: usize,
        bends: &[usize],
    ) -> DesignResult<EntryKey> {
        self.change_bends(source, Some((stationary, bends)))
    }

    /// Restore the most recent open unfold on a sheet.
    ///
    /// # Errors
    /// The sheet is unavailable or has no unpaired unfold.
    pub fn add_refold(&mut self, source: impl Into<SheetTarget>) -> DesignResult<EntryKey> {
        self.change_bends(source, None)
    }

    fn change_bends(
        &mut self,
        source: impl Into<SheetTarget>,
        selection: Option<(usize, &[usize])>,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let target = source.into();
            let (source, body) = self.sheet_body_slot(target)?;
            let (class, spec) = match selection {
                Some((stationary, bends)) => (
                    FeatureClass::Unfold,
                    FeatureGeometry::Unfold {
                        source,
                        body,
                        stationary,
                        bends: bends.to_vec(),
                    },
                ),
                None => (
                    FeatureClass::Refold,
                    FeatureGeometry::Refold { source, body },
                ),
            };
            self.folded_part(source, target.key)?
                .apply(&spec, &[], &|_, refs| self.state.path_segments(refs))?;
            self.add_feature_with_geometry(class, &[], &[], spec)
        })
    }

    /// Fold a sheet along a straight sketch line on the stationary face.
    /// A jog takes a signed panel offset in addition to its bend angle.
    ///
    /// # Errors
    /// Missing selections, off-face lines or bends that do not fit the sheet.
    pub fn add_sheet_bend(
        &mut self,
        source: impl Into<SheetTarget>,
        face: usize,
        line: (EntryKey, usize),
        angle: &str,
        mode: BendMode,
        offset: Option<&str>,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let target = source.into();
            let (source, body) = self.sheet_body_slot(target)?;
            let sketch = self.section_sketch(line.0)?;
            let spec = FeatureGeometry::SheetBend {
                source,
                body,
                face,
                sketch,
                line: line.1,
                mode,
            };
            let (class, roles, inputs) = match (mode, offset) {
                (BendMode::Jog, Some(height)) => {
                    (FeatureClass::Jog, vec![ANGLE, OFFSET], vec![angle, height])
                }
                (BendMode::Jog, None) => return Err(bad("enter a jog offset")),
                (_, Some(_)) => return Err(bad("only jogs take an offset")),
                (_, None) => (FeatureClass::Fold, vec![ANGLE], vec![angle]),
            };
            self.folded_part(source, target.key)?.apply(
                &spec,
                &self.flange_inputs(&roles, &inputs)?,
                &|_, refs| self.state.path_segments(refs),
            )?;
            self.add_feature_with_geometry(class, &roles, &inputs, spec)
        })
    }

    /// Roll a hem around a straight edge of the previous sheet feature.
    /// Only the dimensions that apply to the section are added to the timeline.
    ///
    /// # Errors
    /// Missing sheet, stale edge or an invalid section. Failed edits leave no timeline entry.
    pub fn add_hem(
        &mut self,
        source: impl Into<SheetTarget>,
        edge: usize,
        dimensions: HemSize<'_>,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let target = source.into();
            let (source, body) = self.sheet_body_slot(target)?;
            let mut folded = self.folded_part(source, target.key)?;
            let spec = FeatureGeometry::Hem {
                source,
                body,
                edge,
                style: dimensions.style,
                flipped: dimensions.flipped,
                tangent: dimensions.tangent,
            };
            let (roles, inputs) = dimensions.parameters();
            folded.apply(&spec, &self.flange_inputs(&roles, &inputs)?, &|_, refs| {
                self.state.path_segments(refs)
            })?;
            self.add_feature_with_geometry(FeatureClass::Hem, &roles, &inputs, spec)
        })
    }

    /// Rebuild a hem against its original stock. The driving handles of
    /// dimensions common to both cross sections stay attached.
    ///
    /// # Errors
    /// Roll back before the hem. Invalid edges or dimensions reject the edit.
    pub fn redefine_hem(
        &mut self,
        key: EntryKey,
        edge: usize,
        dimensions: HemSize<'_>,
    ) -> DesignResult<()> {
        api(|| {
            self.edit_gate(key)?;
            let entry = self.entry_index(key)?;
            let Some(FeatureGeometry::Hem { source, body, .. }) = self.feature_geometry(key)?
            else {
                return Err(bad("expected a hem"));
            };
            let stock = self.sheet_part_before(entry, body)?;
            let spec = FeatureGeometry::Hem {
                source,
                body,
                edge,
                style: dimensions.style,
                flipped: dimensions.flipped,
                tangent: dimensions.tangent,
            };
            let (roles, inputs) = dimensions.parameters();
            self.folded_part(source, Some(stock))?.apply(
                &spec,
                &self.flange_inputs(&roles, &inputs)?,
                &|_, refs| self.state.path_segments(refs),
            )?;
            let fields = roles
                .into_iter()
                .zip(inputs)
                .map(|(name, text)| (name.to_owned(), text.to_owned()))
                .collect();
            self.commit(
                "redefine hem",
                true,
                vec![crate::journal::Op::SetSheetOperation {
                    entry,
                    spec,
                    dimensions: Some(fields),
                }],
            )
        })
    }

    /// Change the fixed panel and bend selection of an unfold. An empty
    /// list opens every bend.
    ///
    /// # Errors
    /// Requires the original folded stock and a valid face selection.
    pub fn edit_unfold(
        &mut self,
        key: EntryKey,
        stationary: usize,
        bends: &[usize],
    ) -> DesignResult<()> {
        api(|| {
            self.edit_gate(key)?;
            let entry = self.entry_index(key)?;
            let Some(FeatureGeometry::Unfold { source, body, .. }) = self.feature_geometry(key)?
            else {
                return Err(bad("expected an unfold"));
            };
            let stock = self.sheet_part_before(entry, body)?;
            let spec = FeatureGeometry::Unfold {
                source,
                body,
                stationary,
                bends: bends.to_vec(),
            };
            self.folded_part(source, Some(stock))?
                .apply(&spec, &[], &|_, refs| self.state.path_segments(refs))?;
            self.commit(
                "edit unfolded bends",
                true,
                vec![crate::journal::Op::SetSheetOperation {
                    entry,
                    spec,
                    dimensions: None,
                }],
            )
        })
    }

    /// Original panel identity of a sheet operation, including a child of a rip.
    ///
    /// # Errors
    /// The feature has no upstream panel.
    pub fn sheet_input_body(&self, key: EntryKey) -> DesignResult<BodyKey> {
        api(|| {
            let entry = self.entry_index(key)?;
            let (_, body) = self
                .feature_geometry(key)?
                .and_then(|g| g.sheet_input())
                .ok_or_else(|| bad("expected a sheet operation"))?;
            self.sheet_part_before(entry, body)
        })
    }

    /// Resolve unfold and refold partners in timeline order, including features
    /// rolled back for editing. Separate parts keep independent stacks.
    ///
    /// # Errors
    /// Missing stock or an unpaired refold.
    pub fn bend_partner(&self, key: EntryKey) -> DesignResult<Option<EntryKey>> {
        api(|| {
            let id = self.entry_index(key)?;
            let stock = self.sheet_input_body(key)?;
            let mut pending = Vec::new();
            for entry in &self.state.entries {
                if entry.suppressed {
                    continue;
                }
                let Some(
                    op @ (FeatureGeometry::Unfold { body, .. }
                    | FeatureGeometry::Refold { body, .. }),
                ) = self.state.feature_geometry.get(&entry.index)
                else {
                    continue;
                };
                if self.sheet_part_before(entry.index, *body)? != stock {
                    continue;
                }
                if matches!(op, FeatureGeometry::Unfold { .. }) {
                    pending.push(entry.index);
                } else {
                    let origin = pending
                        .pop()
                        .ok_or_else(|| bad("refold has no matching unfold"))?;
                    if entry.index == id {
                        return Ok(Some(self.state.entry_key(origin)));
                    }
                    if origin == id {
                        return Ok(Some(self.state.entry_key(entry.index)));
                    }
                }
            }
            Ok(None)
        })
    }

    /// Whether the body still has a live sheet history. A direct solid edit
    /// that invalidated its panels also invalidates the sheet classification.
    ///
    /// # Errors
    /// The body belongs to another design or is no longer present.
    pub fn body_is_sheet_metal(&self, body: BodyKey) -> DesignResult<bool> {
        api(|| {
            let body_record = self
                .state
                .bodies()
                .into_iter()
                .find(|b| self.body_key(b.source, b.ordinal) == body)
                .ok_or_else(|| bad("missing body"))?;
            Ok(self.sheet_history(body, body_record.component).is_ok())
        })
    }

    /// Identity of the current pattern, stable across dimension edits and
    /// different after deletion and creation of a replacement.
    ///
    /// # Errors
    /// The component is missing or belongs to another document.
    pub fn flat_pattern_serial(&self, component: ComponentKey) -> DesignResult<Option<u64>> {
        api(|| {
            Ok(self
                .state
                .assets
                .patterns
                .get(&self.component_index(component)?)
                .map(|s| s.serial))
        })
    }

    /// Resolve the saved panel and anchor of a component's flat pattern.
    ///
    /// # Errors
    /// Stale component, removed panel or missing sheet history.
    pub fn flat_pattern_selection(
        &self,
        component: ComponentKey,
    ) -> DesignResult<Option<(usize, SheetTarget, Option<usize>)>> {
        api(|| {
            let owner = self.component_index(component)?;
            let Some(selection) = self.state.assets.patterns.get(&owner) else {
                return Ok(None);
            };
            let key = self.body_key(selection.source, selection.ordinal);
            let body = self
                .solid_body_keys()
                .into_iter()
                .find_map(|(i, id)| (id == key).then_some(i))
                .ok_or_else(|| bad("missing folded sheet"))?;
            if self.solid_body_components().get(body) != Some(&component) {
                return Err(bad("the sheet has moved to another component"));
            }
            let feature = self.sheet_history(key, owner)?;
            Ok(Some((
                body,
                SheetTarget {
                    feature,
                    key: Some(key),
                },
                selection.anchor,
            )))
        })
    }

    /// Rebuild the component's flat pattern at the current marker. A component
    /// without a saved pattern returns None.
    ///
    /// # Errors
    /// Missing component or an invalidated sheet, bend or anchor.
    pub fn component_flat_pattern(
        &self,
        component: ComponentKey,
    ) -> DesignResult<Option<FlatPattern>> {
        api(|| {
            self.flat_pattern_selection(component)?
                .map(|(_, sheet, face)| self.flange_flat_pattern(sheet, face))
                .transpose()
        })
    }

    /// Save the development of a sheet in its owning component. Pass a planar
    /// face index, or None to use the largest wall during each rebuild.
    ///
    /// # Errors
    /// Stale or non-sheet body, unusable anchor, failed unfolding or a component
    /// that already owns a pattern.
    pub fn create_flat_pattern(
        &mut self,
        body: BodyKey,
        stationary: Option<usize>,
    ) -> DesignResult<FlatPattern> {
        api(|| {
            let row = self
                .state
                .bodies()
                .into_iter()
                .find(|b| self.body_key(b.source, b.ordinal) == body)
                .ok_or_else(|| bad("missing sheet body"))?;
            if self.state.assets.patterns.contains_key(&row.component) {
                return Err(bad("the component already has a flat pattern"));
            }
            let source = self.sheet_history(body, row.component)?;
            let pattern = self
                .folded_part(self.entry_index(source)?, Some(body))?
                .unfold(stationary)?;
            let stored = SheetPattern {
                serial: self.state_revision(),
                source: body.source(),
                ordinal: body.ordinal(),
                anchor: stationary,
                centre_lines_hidden: false,
                extent_lines_hidden: false,
            };
            self.commit(
                "create flat pattern",
                true,
                vec![Op::Asset(AssetOp::FlatPattern(row.component, Some(stored)))],
            )?;
            Ok(pattern)
        })
    }

    /// The light bulb of one bend-line body of the component's flat pattern (`extent`
    /// picks the extent lines, else the centre lines); `None` without a flat pattern.
    ///
    /// # Errors
    /// Stale component.
    pub fn flat_pattern_lines_light_bulb(
        &self,
        component: ComponentKey,
        extent: bool,
    ) -> DesignResult<Option<bool>> {
        api(|| {
            let owner = self.component_index(component)?;
            Ok(self
                .state
                .bulb(crate::journal::BulbTarget::FlatPatternLines(owner, extent)))
        })
    }

    /// Sets the light bulb of one bend-line body of the component's flat pattern: one
    /// undo step for a real change, nothing for the current value.
    ///
    /// # Errors
    /// Stale component, or a component without a flat pattern.
    pub fn set_flat_pattern_lines_light_bulb(
        &mut self,
        component: ComponentKey,
        extent: bool,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let owner = self.component_index(component)?;
            let target = crate::journal::BulbTarget::FlatPatternLines(owner, extent);
            match self.state.bulb(target) {
                None => Err(bad("the component has no flat pattern")),
                Some(current) if current == on => Ok(true),
                Some(_) => {
                    self.commit(
                        "change visibility",
                        true,
                        vec![Op::SetLightBulbs(vec![(target, on)])],
                    )?;
                    Ok(true)
                }
            }
        })
    }

    /// Delete the development, keeping the folded history intact.
    ///
    /// # Errors
    /// Stale component or an unavailable design.
    pub fn delete_flat_pattern(&mut self, component: ComponentKey) -> DesignResult<bool> {
        api(|| {
            let owner = self.component_index(component)?;
            if !self.state.assets.patterns.contains_key(&owner) {
                return Ok(false);
            }
            self.commit(
                "delete flat pattern",
                true,
                vec![Op::Asset(AssetOp::FlatPattern(owner, None))],
            )?;
            Ok(true)
        })
    }

    /// Unfold an entry's sheet using a stationary face, or its largest wall.
    /// The returned pattern owns its geometry and bend-line information.
    ///
    /// # Errors
    /// Unavailable sheet, invalid face or a bend the kernel cannot unfold.
    pub fn flange_flat_pattern(
        &self,
        key: impl Into<SheetTarget>,
        face: Option<usize>,
    ) -> DesignResult<FlatPattern> {
        api(|| {
            let target = key.into();
            self.folded_part(self.entry_index(target.feature)?, target.key)?
                .unfold(face)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn all_return_sections_keep_one_body_and_a_live_feature_chain() -> DesignResult<()> {
        for style in [
            HemStyle::Flat,
            HemStyle::Open,
            HemStyle::Rolled,
            HemStyle::Teardrop,
            HemStyle::Rope,
            HemStyle::Double,
        ] {
            let mut d = Design::new_parametric();
            let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
            d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
            let base = d.add_base_flange(k, 0, "2.5 mm", "2.5 mm", SheetSide::Positive)?;
            let sheet = d.folded_sheet(d.entry_index(base)?)?.body()?;
            let edge = sheet
                .edges()
                .into_iter()
                .position(|edge| {
                    sheet.edge_ends(edge).is_some_and(|(a, b)| {
                        (a.y - 6.).abs() < 1e-7
                            && (b.y - 6.).abs() < 1e-7
                            && a.z.abs() < 1e-7
                            && b.z.abs() < 1e-7
                    })
                })
                .unwrap();
            let inputs = HemSize {
                style,
                length: "2 cm",
                radius: "5 mm",
                angle: "180 deg",
                gap: "2 mm",
                setback: "0 mm",
                flipped: false,
                tangent: false,
            };
            assert!(d.add_hem(base, usize::MAX, inputs).is_err());
            let hem = d.add_hem(base, edge, inputs)?;
            assert_eq!(d.sheet_metal_source(0)?, hem);
            assert_eq!(d.solid_bodies().len(), 1);
            let shape = d.solid_bodies()[0].bounding_box();
            assert!(shape.min.z < -0.24, "{style:?}: {shape:?}");
            assert!(d.add_hem(base, edge, inputs).is_err());
            if style == HemStyle::Flat {
                let length = d.entry_parameters(hem)[0];
                d.roll_to(hem, true)?;
                let open = HemSize {
                    style: HemStyle::Open,
                    length: "25 mm",
                    ..inputs
                };
                assert!(d.redefine_hem(hem, usize::MAX, open).is_err());
                d.redefine_hem(hem, edge, open)?;
                assert_eq!(d.entry_parameters(hem)[0], length);
                assert_eq!(d.entry_parameters(hem).len(), 2);
                d.move_to_end()?;
                assert_eq!(d.sheet_metal_source(0)?, hem);
                assert!((d.parameter_value(length)? - 2.5).abs() < 1e-8);
                d.undo()?;
                d.undo()?;
                d.undo()?;
                assert_eq!(d.entry_parameters(hem), [length]);
            }
            d.undo()?;
            assert_eq!(d.sheet_metal_source(0)?, base);
        }
        Ok(())
    }

    #[test]
    fn open_chain_tracks_height_from_mixed_line_directions() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let a = d.add_sketch_line(k, [6., 0., 0.], [0., 0., 0.])?;
        let b = d.add_sketch_line(k, [6., 4., 0.], [6., 0., 0.])?;
        let c = d.add_sketch_line(k, [9., 5., 0.], [9., 0., 0.])?;
        let input = ContourSize {
            height: "20 mm",
            thickness: "2.5 mm",
            radius: "2.5 mm",
            side: SheetSide::Positive,
            symmetric: true,
        };
        assert!(d.add_contour_flange(k, &[a, c], input).is_err());
        assert!(d.solid_bodies().is_empty());
        let f = d.add_contour_flange(k, &[a, b], input)?;
        assert_eq!(d.sheet_metal_source(0)?, f);
        let bb = d.solid_bodies()[0].bounding_box();
        assert!((bb.max.z - 2.).abs() < 1e-7 && (bb.min.z + 2.).abs() < 1e-7);
        let pattern = d.flange_flat_pattern(f, None)?;
        assert_eq!(pattern.bend_line_edges().len(), 2);
        let h = d.entry_parameters(f)[2];
        d.set_parameter_expression(h, "3 cm")?;
        assert!((d.solid_bodies()[0].bounding_box().max.z - 3.).abs() < 1e-7);
        Ok(())
    }

    #[test]
    fn a_new_sheet_component_uses_the_original_sketch_and_one_undo_step() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let owner = d.active_component();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(sketch, [0., 0.], [10., 6.])?;
        let dimensions = ContourSize {
            thickness: "2 mm",
            radius: "1 mm",
            height: "",
            symmetric: false,
            side: SheetSide::Positive,
        };
        let k = d.form_flange(sketch, SheetSection::Profile(0), dimensions, None, true)?;
        assert_eq!(d.active_component(), owner);
        let c = d.solid_body_components()[0];
        assert_ne!(c, owner);
        assert!(d.component_entries(c)?.contains(&k));
        assert_eq!(d.flange_sketch(k)?, sketch);
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - 12.).abs() < 1e-6);
        d.undo()?;
        assert_eq!(d.all_components(), [owner]);
        assert!(d.solid_bodies().is_empty());
        d.redo()?;
        assert_eq!(d.solid_body_components(), [c]);
        Ok(())
    }

    #[test]
    fn unequal_contour_extents_are_independent_model_parameters() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let line = d.add_sketch_line(k, [0.; 3], [6., 0., 0.])?;
        let size = ContourSize {
            thickness: "2 mm",
            radius: "2 mm",
            height: "3 cm",
            symmetric: false,
            side: SheetSide::Positive,
        };
        let flange = d.add_contour_span(k, &[line], size, Some("12 mm"))?;
        let bounds = |d: &Design| {
            let range = d.solid_bodies()[0].bounding_box();
            (range.min.z, range.max.z)
        };
        let (lo, hi) = bounds(&d);
        assert!(
            (lo + 1.2).abs() < 1e-6 && (hi - 3.).abs() < 1e-6,
            "{lo} {hi}"
        );
        let params = d.entry_parameters(flange);
        d.set_parameter_expression(params[4], "20 mm")?;
        let (lo, hi) = bounds(&d);
        assert!((lo + 2.).abs() < 1e-6 && (hi - 3.).abs() < 1e-6);
        Ok(())
    }

    #[test]
    fn centered_wall_tracks_its_width_and_reopens_with_its_original_edge() -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let base = d.add_base_flange(k, 0, "2.5 mm", "2.5 mm", SheetSide::Positive)?;
        let stock = d.folded_sheet(d.entry_index(base)?)?.body()?;
        let edge = stock
            .edges()
            .into_iter()
            .position(|e| {
                stock.edge_ends(e).is_some_and(|(a, b)| {
                    (a.y - 6.).abs() < 1e-7
                        && (b.y - 6.).abs() < 1e-7
                        && a.z.abs() < 1e-7
                        && b.z.abs() < 1e-7
                })
            })
            .unwrap();
        let selected = |w| [(edge, EdgeSpan::Symmetric(w))];
        assert!(
            d.add_edge_walls(
                base,
                &selected("0 mm"),
                "2 cm",
                "90 deg",
                WallPlacement::default()
            )
            .is_err()
        );
        assert!(
            d.add_edge_walls(
                base,
                &selected("51 mm"),
                "2 cm",
                "90 deg",
                WallPlacement::default()
            )
            .is_err()
        );
        let feature = d.add_edge_walls(
            base,
            &selected("40 mm"),
            "2 cm",
            "90 deg",
            WallPlacement::default(),
        )?;
        let before = d.solid_bodies()[0].volume(1e-7).unwrap();
        let feature_count = d.timeline_count()?;
        let flipped = WallPlacement {
            flipped: true,
            ..Default::default()
        };
        assert!(
            d.set_wall_placement(
                feature,
                WallPlacement {
                    datum: 9,
                    ..flipped
                }
            )
            .is_err()
        );
        d.set_wall_placement(feature, flipped)?;
        assert!(d.solid_bodies()[0].bounding_box().max.z > 1.);
        assert_eq!(d.timeline_count()?, feature_count);
        d.undo()?;
        assert!(d.solid_bodies()[0].bounding_box().min.z < -1.);
        let width = d.entry_parameters(feature)[2];
        d.set_parameter_expression(width, "45 mm")?;
        let after = d.solid_bodies()[0].volume(1e-7).unwrap();
        assert!(after > before, "{before} -> {after}");
        let mut cut = BendRelief {
            shape: ReliefForm::Round,
            width: Some("1 mm"),
            depth: Some("2.5 mm"),
            remnant: Some("0.5 mm"),
        };
        d.set_flange_relief_override(feature, Some(cut))?;
        let round = d.solid_bodies()[0].volume(1e-7).unwrap();
        assert_eq!(d.entry_parameters(feature)[2], width);
        assert_eq!(d.entry_parameters(feature).len(), 6);
        let body = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        assert!((body.solid_bodies()[0].volume(1e-7).unwrap() - round).abs() < 1e-6);
        cut.shape = ReliefForm::Straight;
        d.set_flange_relief_override(feature, Some(cut))?;
        let square = d.solid_bodies()[0].volume(1e-7).unwrap();
        assert!(square < round, "straight {square}, round {round}");
        cut.shape = ReliefForm::Tear;
        d.set_flange_relief_override(feature, Some(cut))?;
        assert_eq!(d.entry_parameters(feature).len(), 3);
        assert!(d.solid_bodies()[0].volume(1e-7).unwrap() > round);
        d.set_flange_relief_override(feature, None)?;
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - after).abs() < 1e-6);
        for _ in 0..4 {
            d.undo()?;
        }
        let reopened = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        let current = reopened.sheet_metal_source(0)?;
        assert_eq!(reopened.entry_parameters(current).len(), 3);
        assert!((reopened.solid_bodies()[0].volume(1e-7).unwrap() - after).abs() < 1e-6);
        d.undo()?;
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - before).abs() < 1e-6);
        Ok(())
    }

    #[test]
    fn edge_flange_replays_through_archive_and_flattening() -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let base = d.add_base_flange(k, 0, "2.5 mm", "2.5 mm", SheetSide::Positive)?;
        assert_eq!(d.sheet_metal_source(0)?, base);
        let sheet = d.folded_sheet(d.entry_index(base)?)?.body()?;
        let i = sheet
            .edges()
            .into_iter()
            .position(|edge| {
                sheet.edge_ends(edge).is_some_and(|(a, b)| {
                    (a.y - 6.).abs() < 1e-7
                        && (b.y - 6.).abs() < 1e-7
                        && a.z.abs() < 1e-7
                        && b.z.abs() < 1e-7
                })
            })
            .unwrap();
        let wall = d.add_edge_flange(base, &[i], "20 mm", "90 deg", false)?;
        assert_eq!(d.sheet_metal_source(0)?, wall);
        assert_eq!(d.solid_bodies().len(), 1);
        assert!((d.solid_bodies()[0].bounding_box().min.z + 1.75).abs() < 1e-6);
        let flat = d.flange_flat_pattern(wall, None)?;
        assert_eq!(flat.bend_line_edges().len(), 2);
        assert!((flat.flat_body().bounding_box().max.x - 10.).abs() < 1e-6);
        let length = d.entry_parameters(wall)[0];
        d.set_parameter_expression(length, "3 cm")?;
        let after = d.flange_flat_pattern(wall, None)?;
        assert!(
            (after.flat_body().bounding_box().max.y - flat.flat_body().bounding_box().max.y - 1.)
                .abs()
                < 1e-6
        );
        let depth = after.flat_body().bounding_box().max.y;
        assert!(d.set_flange_radius_override(wall, Some("0 mm")).is_err());
        assert_eq!(d.entry_parameters(wall).len(), 2);
        d.set_flange_radius_override(wall, Some("5 mm"))?;
        assert_eq!(length, d.entry_parameters(wall)[0]);
        let radius = d.entry_parameters(wall)[2];
        assert!((d.parameter_value(radius)? - 0.5).abs() < 1e-8);
        let changed = d
            .flange_flat_pattern(wall, None)?
            .flat_body()
            .bounding_box()
            .max
            .y;
        assert!((depth - changed).abs() > 1e-6);
        let copy = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        let edited = copy.sheet_metal_source(0)?;
        assert_eq!(copy.entry_parameters(edited).len(), 3);
        assert!(
            (copy
                .flange_flat_pattern(edited, None)?
                .flat_body()
                .bounding_box()
                .max
                .y
                - changed)
                .abs()
                < 1e-6
        );
        d.set_flange_radius_override(wall, None)?;
        assert_eq!(d.entry_parameters(wall).len(), 2);
        assert_eq!(d.entry_parameters(wall)[0], length);
        d.undo()?;
        assert_eq!(d.entry_parameters(wall)[2], radius);
        d.undo()?;
        let restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        let rebuilt = restored.flange_flat_pattern(restored.sheet_metal_source(0)?, None)?;
        assert_eq!(rebuilt.bend_line_edges().len(), 2);
        assert_eq!(
            rebuilt.flat_body().bounding_box(),
            after.flat_body().bounding_box()
        );
        d.undo()?;
        d.undo()?;
        assert_eq!(d.sheet_metal_source(0)?, base);
        assert_eq!(d.solid_bodies()[0].faces().len(), 6);
        Ok(())
    }

    #[test]
    fn seam_closure_uses_both_wall_edges_and_a_unitless_overlap() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let base = d.add_base_flange(k, 0, "2.5 mm", "2.5 mm", SheetSide::Positive)?;
        let sheet = d.folded_sheet(d.entry_index(base)?)?.body()?;
        let along: Vec<_> = sheet
            .edges()
            .into_iter()
            .enumerate()
            .filter_map(|(i, e)| {
                let (a, b) = sheet.edge_ends(e)?;
                let on_rim = (a.x - 10.).abs() < 1e-7 && (b.x - 10.).abs() < 1e-7
                    || (a.y - 6.).abs() < 1e-7 && (b.y - 6.).abs() < 1e-7;
                (on_rim && a.z.abs() < 1e-7 && b.z.abs() < 1e-7).then_some(i)
            })
            .collect();
        let walls = d.add_edge_flange(base, &along, "20 mm", "90 deg", false)?;
        let sheet = d.folded_sheet(d.entry_index(walls)?)?.body()?;
        let at = |x: f64, y: f64| {
            sheet.edges().into_iter().position(|e| {
                sheet.edge_ends(e).is_some_and(|(a, b)| {
                    (a.x - x).abs() < 1e-6
                        && (a.y - y).abs() < 1e-6
                        && (b.x - x).abs() < 1e-6
                        && (b.y - y).abs() < 1e-6
                        && (a.z - b.z).abs() > 1.
                })
            })
        };
        let sides = [at(10., 6.25).unwrap(), at(10.25, 6.).unwrap()];
        let original = sheet.volume();
        let before = d.solid_bodies()[0].volume(1e-6).unwrap();
        assert!(
            d.add_corner_closure(walls, sides, "1 mm", Some(("1.01", false)))
                .is_err()
        );
        let seam = d.add_corner_closure(walls, sides, "1 mm", None)?;
        let gap = d.folded_sheet(d.entry_index(seam)?)?.body()?.volume();
        assert!((gap - original).abs() > 1e-6);
        d.undo()?;
        for reverse in [false, true] {
            let seam = d.add_corner_closure(walls, sides, "1 mm", Some(("0.25", reverse)))?;
            let inputs = d.entry_parameters(seam);
            assert_eq!(inputs.len(), 2);
            assert!(d.parameter_unit(inputs[1])?.is_empty());
            d.set_parameter_expression(inputs[1], "0.75")?;
            let sheet = d.folded_sheet(d.entry_index(seam)?)?.body()?;
            // The lead wall covers three quarters of the mating thickness.
            let (x, y) = if reverse {
                (10.25, 6.4375)
            } else {
                (10.4375, 6.25)
            };
            assert!(
                sheet
                    .vertices()
                    .into_iter()
                    .any(
                        |v| sheet.vertex_point(v).is_some_and(|p| (p.x - x).abs() < 1e-6
                            && (p.y - y).abs() < 1e-6
                            && (p.z + 1.75).abs() < 1e-6)
                    )
            );

            assert_eq!(d.sheet_metal_source(0)?, seam);
            assert_eq!(
                d.flange_flat_pattern(seam, None)?.bend_line_edges().len(),
                4
            );
            d.undo()?;
            d.undo()?;
            assert_eq!(d.solid_bodies()[0].volume(1e-6).unwrap(), before);
            assert_eq!(
                d.folded_sheet(d.entry_index(walls)?)?.body()?.volume(),
                original
            );
        }
        Ok(())
    }

    #[test]
    fn stored_development_owns_a_specific_rip_part_and_refreshes_on_recompute() -> DesignResult<()>
    {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        let mut d = Design::new_parametric();
        let comp = d.active_component();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let first = d.add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Positive)?;
        let plate = d.folded_sheet(d.entry_index(first)?)?.body()?;
        let pick = |x: f64, y: f64| {
            plate
                .vertices()
                .into_iter()
                .position(|v| {
                    plate.vertex_point(v).is_some_and(|p| {
                        (p.x - x).abs() < 1e-8 && (p.y - y).abs() < 1e-8 && p.z.abs() < 1e-8
                    })
                })
                .unwrap()
        };
        let a = pick(0., 0.);
        let b = pick(10., 6.);
        let cut = d.add_sheet_rip(
            first,
            RipKind::Between(RipEnd::Vertex(a), RipEnd::Vertex(b)),
            "1 mm",
            ["", ""],
        )?;
        let panels = d.solid_body_keys();
        assert!(d.body_is_sheet_metal(panels[&1])?);
        assert!(d.create_flat_pattern(panels[&1], Some(usize::MAX)).is_err());
        assert!(d.component_flat_pattern(comp)?.is_none());
        let pattern = d.create_flat_pattern(panels[&1], None)?;
        assert!(d.delete_flat_pattern(comp)?);
        assert!(d.component_flat_pattern(comp)?.is_none());
        d.undo()?;
        assert!(d.create_flat_pattern(panels[&0], None).is_err());
        assert_eq!(d.flat_pattern_selection(comp)?.unwrap().0, 1);
        let initial = pattern.flat_body().volume(1e-6).unwrap();
        d.set_parameter_expression(d.entry_parameters(cut)[0], "3 mm")?;
        let area = d
            .component_flat_pattern(comp)?
            .unwrap()
            .flat_body()
            .volume(1e-6)
            .unwrap();
        assert!(area < initial - 0.01);
        // The bend-line bodies' light bulbs start on; hiding the extent lines is kept by
        // the saved pattern.
        assert_eq!(d.flat_pattern_lines_light_bulb(comp, false)?, Some(true));
        assert_eq!(d.flat_pattern_lines_light_bulb(comp, true)?, Some(true));
        assert!(d.set_flat_pattern_lines_light_bulb(comp, true, false)?);
        assert_eq!(d.flat_pattern_lines_light_bulb(comp, true)?, Some(false));
        assert_eq!(d.flat_pattern_lines_light_bulb(comp, false)?, Some(true));
        let mut reopened = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        let comp = reopened.active_component();
        assert_eq!(
            reopened.flat_pattern_lines_light_bulb(comp, true)?,
            Some(false)
        );
        assert_eq!(
            reopened.flat_pattern_lines_light_bulb(comp, false)?,
            Some(true)
        );
        assert_eq!(reopened.flat_pattern_selection(comp)?.unwrap().0, 1);
        assert_eq!(
            reopened
                .component_flat_pattern(comp)?
                .unwrap()
                .flat_body()
                .volume(1e-6)
                .unwrap(),
            area
        );
        assert!(reopened.delete_flat_pattern(comp)?);
        assert_eq!(reopened.flat_pattern_lines_light_bulb(comp, true)?, None);
        assert!(
            reopened
                .set_flat_pattern_lines_light_bulb(comp, true, true)
                .is_err()
        );
        assert!(!reopened.delete_flat_pattern(comp)?);
        assert!(reopened.component_flat_pattern(comp)?.is_none());
        assert_eq!(reopened.solid_bodies().len(), 2);
        reopened.undo()?;
        assert!(reopened.component_flat_pattern(comp)?.is_some());
        reopened.redo()?;
        assert!(reopened.component_flat_pattern(comp)?.is_none());
        Ok(())
    }

    #[test]
    fn joining_panels_tracks_input_slots_bend_allowance_and_the_retained_body() -> DesignResult<()>
    {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        for reversed in [false, true] {
            let mut d = Design::new_parametric();
            let mut blank = |plane: SketchPlane, end: [f64; 2]| -> DesignResult<()> {
                let k = d.add_sketch_on_frame(None, plane)?;
                d.add_sketch_two_point_rectangle(k, [0., 0.], end)?;
                d.add_base_flange(k, 0, "2.5 mm", "2.5 mm", SheetSide::Positive)?;
                Ok(())
            };
            let floor = (SketchPlane::XY, [10., 6.]);
            let wall = (
                SketchPlane {
                    origin: [0., 7., 1.],
                    ..SketchPlane::XZ
                },
                [10., -4.],
            );
            for (plane, end) in if reversed {
                [wall, floor]
            } else {
                [floor, wall]
            } {
                blank(plane, end)?;
            }
            let before = d.solid_body_keys();
            let edge = |i: usize, y: f64, z: f64| -> DesignResult<_> {
                let target = d.sheet_target(i)?;
                let body = d
                    .folded_part(d.entry_index(target.feature)?, target.key)?
                    .body()?;
                let e = body
                    .edges()
                    .into_iter()
                    .position(|e| {
                        body.edge_ends(e).is_some_and(|(a, b)| {
                            (a.y - y).abs() < 1e-6
                                && (b.y - y).abs() < 1e-6
                                && (a.z - z).abs() < 1e-6
                                && (b.z - z).abs() < 1e-6
                                && (a.x - b.x).abs() > 9.
                        })
                    })
                    .unwrap();
                Ok((target, e))
            };
            let i = usize::from(reversed);
            let first = edge(i, 6., 0.)?;
            let second = edge(1 - i, 7., 1.)?;
            assert!(d.join_sheets(first, first, "2.5 mm").is_err());
            let join = d.join_sheets(first, second, "2.5 mm")?;
            assert_eq!(d.solid_bodies().len(), 1);
            assert_eq!(d.sheet_metal_source(0)?, join);
            assert_eq!(d.solid_body_keys()[&0], before[&i]);
            assert_eq!(
                d.feature_input_bodies(join)?,
                vec![before[&i], before[&(1 - i)]]
            );
            let flat = d.flange_flat_pattern(join, None)?;
            assert_eq!(flat.bend_line_edges().len(), 2);
            let original = flat.flat_body().bounding_box();
            d.set_parameter_expression(d.entry_parameters(join)[0], "3 mm")?;
            let edited = d
                .flange_flat_pattern(join, None)?
                .flat_body()
                .bounding_box();
            assert_ne!(edited, original);
            let restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
            assert_eq!(restored.solid_bodies().len(), 1);
            assert_eq!(
                restored
                    .flange_flat_pattern(restored.sheet_target(0)?, None)?
                    .flat_body()
                    .bounding_box(),
                edited
            );
            d.undo()?;
            d.undo()?;
            assert_eq!(d.solid_body_keys(), before);
        }
        Ok(())
    }

    #[test]
    fn face_and_edge_rips_only_append_the_new_pieces_of_the_picked_panel() -> DesignResult<()> {
        use cw_sheetmetal::body::FaceKind;
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let base = d.add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Positive)?;
        let body = d.folded_sheet(d.entry_index(base)?)?.body()?;
        let long: Vec<_> = body
            .edges()
            .into_iter()
            .enumerate()
            .filter_map(|(i, e)| {
                let (a, b) = body.edge_ends(e)?;
                ((a.x - b.x).abs() > 9.9 && a.z.abs() < 1e-7 && b.z.abs() < 1e-7).then_some(i)
            })
            .collect();
        let walls = d.add_edge_flange(base, &long, "20 mm", "90 deg", false)?;
        let formed = d.folded_sheet(d.entry_index(walls)?)?.body()?;
        let arc = formed
            .faces()
            .into_iter()
            .position(|f| formed.face_kind(f) == Some(FaceKind::BendInner))
            .unwrap();
        let first = d.add_sheet_rip(walls, RipKind::Face(arc), "", ["", ""])?;
        assert!(d.entry_parameters(first).is_empty());
        assert_eq!(d.solid_bodies().len(), 2);
        let original = d.solid_bodies()[1].bounding_box();
        let left = d.folded_sheet(d.entry_index(first)?)?.body()?;
        let edge = left
            .edges()
            .into_iter()
            .position(|e| {
                left.edge_ends(e).is_some_and(|(a, b)| {
                    (a.x - b.x).abs() > 9.9
                        && a.z.abs() < 1e-7
                        && b.z.abs() < 1e-7
                        && left.edge_faces(e).iter().any(|&f| {
                            matches!(
                                left.face_kind(f),
                                Some(FaceKind::BendInner | FaceKind::BendOuter)
                            )
                        })
                })
            })
            .unwrap();
        let part = d.sheet_target(0)?;
        let cut = d.add_sheet_rip(part, RipKind::Along(edge), "1 mm", ["", ""])?;
        assert_eq!(d.solid_bodies().len(), 3);
        assert_eq!(d.sheet_metal_source(0)?, cut);
        assert_eq!(d.sheet_metal_source(1)?, first);
        assert_eq!(d.sheet_metal_source(2)?, cut);
        assert_eq!(d.solid_bodies()[1].bounding_box(), original);
        let gap = d.entry_parameters(cut)[0];
        d.set_parameter_expression(gap, "1.5 mm")?;
        assert_eq!(d.solid_bodies().len(), 3);
        assert_eq!(d.solid_bodies()[1].bounding_box(), original);
        d.undo()?;
        d.undo()?;
        assert_eq!(d.solid_bodies().len(), 2);
        d.undo()?;
        assert_eq!(d.solid_bodies().len(), 1);
        Ok(())
    }

    #[test]
    fn rip_keeps_both_parts_editable_after_archive_and_tracks_operations_on_each_branch()
    -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let blank = d.add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Positive)?;
        let plate = d.folded_sheet(d.entry_index(blank)?)?.body()?;
        let ends = |y: f64| {
            let (i, (start, _)) = plate
                .edges()
                .into_iter()
                .enumerate()
                .find_map(|(i, e)| {
                    let (a, b) = plate.edge_ends(e)?;
                    ((a.y - y).abs() < 1e-6
                        && (b.y - y).abs() < 1e-6
                        && (a.x - b.x).abs() > 9.9
                        && a.z.abs() < 1e-7
                        && b.z.abs() < 1e-7)
                        .then_some((i, (a, b)))
                })
                .unwrap();
            (RipEnd::Edge(i), if start.x < 5. { "4 cm" } else { "6 cm" })
        };
        let (near, one) = ends(0.);
        let (far, two) = ends(6.);
        let cut = RipKind::Between(near, far);
        assert!(
            d.add_sheet_rip(blank, RipKind::Between(near, near), "2 mm", [one, one])
                .is_err()
        );
        let split = d.add_sheet_rip(blank, cut, "2 mm", [one, two])?;
        let keys = d.solid_body_keys();
        assert_eq!(keys.len(), 2);
        assert_eq!(keys[&0].source(), d.entry_index(blank)?);
        assert_eq!(keys[&1].source(), d.entry_index(split)?);
        assert_eq!(d.sheet_metal_source(0)?, split);
        assert_eq!(d.sheet_metal_source(1)?, split);
        let primary = d.sheet_target(0)?;
        let other = d.sheet_target(1)?;
        let area = |body: usize| -> DesignResult<f64> {
            Ok(d.flange_flat_pattern(d.sheet_target(body)?, None)?
                .flat_body()
                .volume(1e-7)
                .unwrap()
                / 0.2)
        };
        assert!((area(0)? - 35.4).abs() < 1e-5);
        assert!((area(1)? - 23.4).abs() < 1e-5);
        let outer = |d: &Design, slot: usize, x: f64| {
            let choice = d.sheet_target(slot).unwrap();
            let part = d
                .folded_part(d.entry_index(choice.feature).unwrap(), choice.key)
                .unwrap()
                .body()
                .unwrap();
            part.edges()
                .into_iter()
                .position(|e| {
                    let Some((a, b)) = part.edge_ends(e) else {
                        return false;
                    };
                    (a.x - x).abs() < 1e-7
                        && (b.x - x).abs() < 1e-7
                        && a.z.abs() < 1e-7
                        && b.z.abs() < 1e-7
                        && (a.y - b.y).abs() > 5.
                })
                .unwrap()
        };
        let wall = d.add_edge_flange(other, &[outer(&d, 1, 0.)], "20 mm", "90 deg", false)?;
        assert_eq!(d.sheet_metal_source(1)?, wall);
        assert_eq!(d.sheet_metal_source(0)?, split);
        assert!(d.solid_bodies()[1].bounding_box().min.z < -1.);
        assert!(d.solid_bodies()[0].bounding_box().min.z.abs() < 1e-6);
        let large = d.add_edge_flange(primary, &[outer(&d, 0, 10.)], "30 mm", "90 deg", false)?;
        assert_eq!(d.solid_body_keys(), keys);
        assert_eq!(d.sheet_metal_source(1)?, wall);
        assert_eq!(d.sheet_metal_source(0)?, large);
        let mut restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        for slot in 0..2 {
            let developed = restored.flange_flat_pattern(restored.sheet_target(slot)?, None)?;
            assert_eq!(developed.bend_line_edges().len(), 2);
            assert_eq!(
                developed.flat_body().bounding_box(),
                d.flange_flat_pattern(d.sheet_target(slot)?, None)?
                    .flat_body()
                    .bounding_box()
            );
        }
        let right = restored.sheet_target(0)?;
        let current = restored
            .folded_part(restored.entry_index(right.feature)?, right.key)?
            .body()?;
        let anchor = current
            .faces()
            .into_iter()
            .position(|face| Some(face) == current.largest_face())
            .unwrap();
        let after = restored.add_unfold(right, anchor, &[])?;
        assert_eq!(restored.sheet_metal_source(0)?, after);
        assert!(restored.solid_bodies()[1].bounding_box().min.z < -1.);
        d.undo()?;
        d.undo()?;
        d.undo()?;
        assert_eq!(d.solid_bodies().len(), 1);
        d.redo()?;
        assert_eq!(d.solid_body_keys(), keys);
        Ok(())
    }

    #[test]
    fn corner_treatments_keep_the_bend_graph_and_trim_the_developed_outline() -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        use std::f64::consts::FRAC_PI_4;
        for (kind, factor) in [
            (CornerTreatment::Fillet, 1. - FRAC_PI_4),
            (CornerTreatment::Chamfer, 0.5),
        ] {
            let mut d = Design::new_parametric();
            let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
            d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
            let base = d.add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Positive)?;
            let sheet = d.folded_sheet(d.entry_index(base)?)?.body()?;
            let corners: Vec<_> = sheet
                .edges()
                .into_iter()
                .enumerate()
                .filter_map(|(i, e)| {
                    let (a, b) = sheet.edge_ends(e)?;
                    ((a.z - b.z).abs() > 0.19 && a.x.abs() < 1e-8).then_some(i)
                })
                .collect();
            assert_eq!(corners.len(), 2);
            assert!(d.add_sheet_corners(base, &[], kind, "5 mm").is_err());
            assert!(
                d.add_sheet_corners(base, &[usize::MAX], kind, "5 mm")
                    .is_err()
            );
            let cut = d.add_sheet_corners(base, &corners, kind, "5 mm")?;
            let expected = (60. - 2. * factor * 0.25) * 0.2;
            let blank = d.flange_flat_pattern(cut, None)?;
            assert!((blank.flat_body().volume(1e-6).unwrap() - expected).abs() < 1e-5);
            let parameter = d.entry_parameters(cut)[0];
            d.set_parameter_expression(parameter, "10 mm")?;
            let volume = (60. - 2. * factor) * 0.2;
            assert!((d.solid_bodies()[0].volume(1e-6).unwrap() - volume).abs() < 1e-5);
            let sheet = d.folded_sheet(d.entry_index(cut)?)?.body()?;
            let free = sheet
                .edges()
                .into_iter()
                .position(|e| {
                    sheet.edge_ends(e).is_some_and(|(a, b)| {
                        (a.x - 10.).abs() < 1e-6
                            && (b.x - 10.).abs() < 1e-6
                            && (a.y - b.y).abs() > 5.9
                            && a.z.abs() < 1e-6
                            && b.z.abs() < 1e-6
                    })
                })
                .unwrap();
            let end = d.add_edge_flange(cut, &[free], "20 mm", "90 deg", false)?;
            let restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
            let flat = restored.flange_flat_pattern(restored.sheet_metal_source(0)?, None)?;
            assert_eq!(flat.bend_line_edges().len(), 2);
            assert_eq!(
                flat.flat_body().bounding_box(),
                d.flange_flat_pattern(end, None)?.flat_body().bounding_box()
            );
            d.undo()?;
            assert_eq!(d.sheet_metal_source(0)?, cut);
        }
        Ok(())
    }

    #[test]
    fn selective_and_complete_unfolds_pair_with_refolds_through_history() -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        use cw_sheetmetal::body::FaceKind;
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let plate = d.add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Positive)?;
        let sheet = d.folded_sheet(d.entry_index(plate)?)?.body()?;
        let edges: Vec<_> = sheet
            .edges()
            .into_iter()
            .enumerate()
            .filter_map(|(i, e)| {
                let (a, b) = sheet.edge_ends(e)?;
                ((a.x - b.x).abs() > 9.9 && a.z.abs() < 1e-7 && b.z.abs() < 1e-7).then_some(i)
            })
            .collect();
        assert_eq!(edges.len(), 2);
        assert!(d.add_unfold(plate, 0, &[]).is_err());
        let walls = d.add_edge_flange(plate, &edges, "20 mm", "90 deg", false)?;
        let before = d.solid_bodies()[0].bounding_box();
        let sheet = d.folded_sheet(d.entry_index(walls)?)?.body()?;
        let anchor = sheet
            .faces()
            .iter()
            .position(|&f| Some(f) == sheet.largest_face())
            .unwrap();
        let bend = sheet
            .faces()
            .iter()
            .position(|&f| sheet.face_kind(f) == Some(FaceKind::BendInner))
            .unwrap();
        assert!(d.add_unfold(walls, bend, &[]).is_err());
        assert!(d.add_unfold(walls, anchor, &[anchor]).is_err());
        let half = d.add_unfold(walls, anchor, &[bend])?;
        assert_eq!(d.bend_partner(half)?, None);
        d.roll_to(half, true)?;
        assert!(d.edit_unfold(half, bend, &[]).is_err());
        d.edit_unfold(half, anchor, &[])?;
        d.move_to_end()?;
        let all = d.solid_bodies()[0].bounding_box();
        assert!((all.max.z - all.min.z - 0.2).abs() < 1e-6);
        d.undo()?;
        d.undo()?;
        d.undo()?;
        let middle = d.solid_bodies()[0].bounding_box();
        assert!(middle.max.y - middle.min.y > before.max.y - before.min.y + 1.);
        assert!(middle.min.z < -1.);
        assert_eq!(d.sheet_metal_source(0)?, half);
        let refold = d.add_refold(half)?;
        assert_eq!(d.bend_partner(half)?, Some(refold));
        assert_eq!(d.bend_partner(refold)?, Some(half));
        assert_eq!(d.solid_bodies()[0].bounding_box(), before);
        assert!(d.add_refold(refold).is_err());
        assert!(d.add_unfold(walls, anchor, &[]).is_err());
        let opened = d.add_unfold(refold, anchor, &[])?;
        let flat = d.solid_bodies()[0].bounding_box();
        assert!((flat.max.z - flat.min.z - 0.2).abs() < 1e-6);
        assert!(flat.max.y - flat.min.y > middle.max.y - middle.min.y + 1.);
        assert_eq!(d.sheet_metal_source(0)?, opened);
        let mut restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        assert_eq!(restored.solid_bodies()[0].bounding_box(), flat);
        assert_eq!(
            restored.bend_partner(restored.sheet_metal_source(0)?)?,
            None
        );
        let end = restored.add_refold(restored.sheet_metal_source(0)?)?;
        assert_eq!(restored.solid_bodies()[0].bounding_box(), before);
        assert_eq!(
            restored
                .flange_flat_pattern(end, None)?
                .bend_line_edges()
                .len(),
            4
        );
        restored.undo()?;
        assert_eq!(restored.solid_bodies()[0].bounding_box(), flat);
        restored.redo()?;
        assert_eq!(restored.solid_bodies()[0].bounding_box(), before);
        Ok(())
    }

    #[test]
    fn folds_and_jogs_replay_the_sketch_line_and_signed_dimensions() -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        for mode in [
            BendMode::Start,
            BendMode::Center,
            BendMode::End,
            BendMode::Jog,
        ] {
            let mut d = Design::new_parametric();
            let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
            d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
            let plate = d.add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Negative)?;
            let sheet = d.folded_sheet(d.entry_index(plate)?)?.body()?;
            let top = sheet
                .faces()
                .into_iter()
                .position(|f| sheet.face_normal(f).is_some_and(|v| v.z > 0.99))
                .unwrap();
            let marks = d.add_sketch_on_frame(None, SketchPlane::XY)?;
            let line = d.add_sketch_line(marks, [4., -1., 0.], [4., 7., 0.])?;
            let offset = (mode == BendMode::Jog).then_some("12 mm");
            assert!(
                d.add_sheet_bend(plate, top, (marks, 100), "90 deg", mode, offset)
                    .is_err()
            );
            assert_eq!(d.sheet_metal_source(0)?, plate);
            let step = d.add_sheet_bend(plate, top, (marks, line), "90 deg", mode, offset)?;
            assert_eq!(d.sheet_metal_source(0)?, step);
            assert_eq!(d.feature_input_bodies(step)?.len(), 1);
            let flat = d.flange_flat_pattern(step, None)?;
            assert_eq!(
                flat.bend_line_edges().len(),
                if offset.is_some() { 4 } else { 2 }
            );
            let bounds = d.solid_bodies()[0].bounding_box();
            assert!(bounds.max.z > 1.);
            if offset.is_some() {
                assert!((bounds.max.z - 1.2).abs() < 1e-6);
            }
            let restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
            assert_eq!(restored.solid_bodies()[0].bounding_box(), bounds);
            let parameters = d.entry_parameters(step);
            d.set_parameter_expression(parameters[0], "60 deg")?;
            assert_ne!(d.solid_bodies()[0].bounding_box(), bounds);
            d.undo()?;
            assert_eq!(d.solid_bodies()[0].bounding_box(), bounds);
            d.set_entry_suppressed(marks, true)?;
            assert!(d.flange_flat_pattern(step, None).is_err());
            assert_eq!(d.solid_bodies()[0].bounding_box().max.z, 0.);
            d.undo()?;
            assert_eq!(d.solid_bodies()[0].bounding_box(), bounds);
        }
        Ok(())
    }

    #[test]
    fn inner_loops_survive_bending_flattening_and_archive() -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        d.add_sketch_circle(k, [2., 3., 0.], 1.)?;
        d.add_sketch_two_point_rectangle(k, [6., 1.], [8., 2.])?;
        let region = (0..d.sketch_profile_count(k)?)
            .find(|&i| d.sketch_profile_area(k, i).unwrap() > 50.)
            .unwrap();
        let base = d.add_base_flange(k, region, "2 mm", "2 mm", SheetSide::Negative)?;
        let expected = (58. - std::f64::consts::PI) * 0.2;
        assert!((d.solid_bodies()[0].volume(1e-6).unwrap() - expected).abs() < 1e-5);
        let flat = d.flange_flat_pattern(base, None)?;
        assert!((flat.flat_body().volume(1e-6).unwrap() - expected).abs() < 1e-5);
        let sheet = d.folded_sheet(d.entry_index(base)?)?.body()?;
        let edge = sheet
            .edges()
            .into_iter()
            .position(|e| {
                sheet.edge_ends(e).is_some_and(|(a, b)| {
                    (a.y - 6.).abs() < 1e-7
                        && (b.y - 6.).abs() < 1e-7
                        && a.z.abs() < 1e-7
                        && b.z.abs() < 1e-7
                })
            })
            .unwrap();
        let wall = d.add_edge_flange(base, &[edge], "20 mm", "90 deg", false)?;
        let after = d.flange_flat_pattern(wall, None)?;
        let restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        let rebuilt = restored.flange_flat_pattern(restored.sheet_metal_source(0)?, None)?;
        assert_eq!(
            rebuilt.flat_body_edges().len(),
            after.flat_body_edges().len()
        );
        assert_eq!(rebuilt.bend_line_edges().len(), 2);
        for face in [rebuilt.top_face(), rebuilt.bottom_face()] {
            assert_eq!(rebuilt.flat_body().face(face).unwrap().loops.len(), 3);
        }
        Ok(())
    }

    #[test]
    fn component_defaults_seed_live_bend_allowance_without_resizing_the_folded_part()
    -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        let mut d = Design::new_parametric();
        let library = Design::sheet_rule_library()?;
        let selected = library.last().unwrap();
        d.set_component_sheet_metal_rule(d.active_component(), &selected.name)?;
        let current = d.sheet_defaults()?;
        assert_eq!(current.name, selected.name);
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let base = d.add_base_flange(k, 0, "2.5 mm", "2.5 mm", SheetSide::Positive)?;
        let factor = d.entry_parameters(base)[2];
        assert!(d.parameter_unit(factor)?.is_empty());
        assert_eq!(d.parameter_value(factor)?, selected.k_factor);
        let sheet = d.folded_sheet(d.entry_index(base)?)?.body()?;
        let i = sheet
            .edges()
            .into_iter()
            .position(|e| {
                sheet.edge_ends(e).is_some_and(|(a, b)| {
                    (a.y - 6.).abs() < 1e-8
                        && (b.y - 6.).abs() < 1e-8
                        && a.z.abs() < 1e-8
                        && b.z.abs() < 1e-8
                })
            })
            .unwrap();
        let wall = d.add_edge_flange(base, &[i], "20 mm", "90 deg", false)?;
        let size = |d: &Design| -> DesignResult<f64> {
            let b = d
                .flange_flat_pattern(d.sheet_metal_source(0)?, None)?
                .flat_body()
                .bounding_box();
            Ok((b.max.x - b.min.x).min(b.max.y - b.min.y))
        };
        d.set_parameter_expression(factor, "0.2")?;
        let initial = size(&d)?;
        let folded = d.solid_bodies()[0].bounding_box();
        d.set_parameter_expression(factor, "0.7")?;
        let delta = size(&d)? - initial;
        assert!(
            (delta - std::f64::consts::FRAC_PI_2 * 0.25 * 0.5).abs() < 1e-5,
            "{delta}"
        );
        assert_eq!(d.solid_bodies()[0].bounding_box(), folded);
        assert_eq!(d.sheet_metal_source(0)?, wall);
        d.set_component_sheet_metal_rule(d.active_component(), &library[0].name)?;
        let restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        assert_eq!(size(&restored)?, size(&d)?);
        assert_eq!(restored.sheet_defaults()?.name, library[0].name);
        Ok(())
    }

    #[test]
    fn open_sections_and_unit_aware_facet_controls_replay_on_their_own_planes() -> DesignResult<()>
    {
        let mut d = Design::new_parametric();
        let mut section = |z: f64, scale: f64| -> DesignResult<_> {
            let k = d.add_sketch_on_frame(
                None,
                SketchPlane {
                    origin: [0., 0., z],
                    ..SketchPlane::XY
                },
            )?;
            let x = scale * 4.;
            let first = d.add_sketch_line(k, [x, 0., 0.], [0.; 3])?;
            let last = d.add_sketch_line(k, [x, 0., 0.], [x, 3. * scale, 0.])?;
            Ok((k, SheetSection::Chain(vec![first, last])))
        };
        let open = [section(0., 1.)?, section(4., 0.5)?];
        let size = LoftedSize {
            thickness: "1 mm",
            radius: "1 mm",
            side: SheetSide::Positive,
            forming: LoftForm::Count,
            limit: "8",
        };
        let wall = d.add_lofted_flange(open, size)?;
        assert_eq!(d.solid_bodies()[0].faces().len(), 14);
        assert_eq!(d.sheet_metal_source(0)?, wall);
        d.undo()?;
        let mut circle = |z: f64, r| -> DesignResult<_> {
            let k = d.add_sketch_on_frame(
                None,
                SketchPlane {
                    origin: [0., 0., z],
                    ..SketchPlane::XY
                },
            )?;
            d.add_sketch_circle(k, [0.; 3], r)?;
            Ok((k, SheetSection::Profile(0)))
        };
        let sections = [circle(0., 2.)?, circle(5., 1.)?];
        for (forming, limit, expect) in [
            (LoftForm::Angle, "45 deg", std::f64::consts::FRAC_PI_4),
            (LoftForm::Distance, "15 mm", 1.5),
            (LoftForm::Chord, "1 mm", 0.1),
        ] {
            let key = d.add_lofted_flange(
                sections.clone(),
                LoftedSize {
                    forming,
                    limit,
                    ..size
                },
            )?;
            let t = d.entry_parameters(key)[3];
            assert!((d.parameter_value(t)? - expect).abs() < 1e-7);
            assert!(d.solid_bodies()[0].faces().len() > 12);
            d.undo()?;
            assert!(d.solid_bodies().is_empty());
        }
        Ok(())
    }

    #[test]
    fn lofted_flanges_preserve_section_order_facet_edits_and_die_form() -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        let mut d = Design::new_parametric();
        let a = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_circle(a, [0.; 3], 2.)?;
        let b = d.add_sketch_on_frame(
            None,
            SketchPlane {
                origin: [0., 0., 5.],
                ..SketchPlane::XY
            },
        )?;
        d.add_sketch_circle(b, [0.; 3], 1.)?;
        let profiles = [(a, SheetSection::Profile(0)), (b, SheetSection::Profile(0))];
        let size = LoftedSize {
            thickness: "1 mm",
            radius: "1 mm",
            side: SheetSide::Positive,
            forming: LoftForm::Count,
            limit: "8",
        };
        assert!(
            d.add_lofted_flange(
                profiles.clone(),
                LoftedSize {
                    limit: "-1",
                    ..size
                }
            )
            .is_err()
        );
        let k = d.add_lofted_flange(profiles.clone(), size)?;
        assert_eq!(d.sheet_metal_source(0)?, k);
        assert_eq!(d.solid_bodies()[0].faces().len(), 64);
        let facets = d.entry_parameters(k)[3];
        assert!(d.parameter_unit(facets)?.is_empty());
        d.set_parameter_expression(facets, "12")?;
        assert_eq!(d.solid_bodies()[0].faces().len(), 96);
        let restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        assert_eq!(restored.solid_bodies()[0].faces().len(), 96);
        d.undo()?;
        d.undo()?;
        let die = d.add_lofted_flange(
            profiles,
            LoftedSize {
                forming: LoftForm::Die,
                limit: "",
                ..size
            },
        )?;
        assert_eq!(d.entry_parameters(die).len(), 3);
        assert_eq!(d.solid_bodies()[0].faces().len(), 4);
        d.set_entry_suppressed(b, true)?;
        assert!(d.solid_bodies().is_empty());
        d.undo()?;
        assert_eq!(d.solid_bodies().len(), 1);
        Ok(())
    }

    #[test]
    fn document_rules_follow_renames_replay_and_undo() -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let source = SheetMetalRules::library().item(0).unwrap();
        let id = d.copy_sheet_rule(&source, "Custom")?;
        d.edit_sheet_rule(id, |r| {
            r.thickness().set_expression("2 mm")?;
            r.bend_radius().set_expression("2 * Thickness")
        })?;
        d.set_component_sheet_metal_rule(d.active_component(), "Custom")?;
        let base = d.add_base_flange(k, 0, "2 mm", "4 mm", SheetSide::Positive)?;
        let params = d.entry_parameters(base);
        d.set_parameter_expression(params[2], "0.32")?;
        assert!(d.edit_sheet_rule(id, SheetMetalRule::delete_me).is_err());
        d.edit_sheet_rule(id, |r| {
            r.set_name("Panel")?;
            r.set_k_factor(0.55)?;
            r.thickness().set_expression("3 mm")
        })?;
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - 18.).abs() < 1e-7);
        assert!((d.parameter_value(params[1])? - 0.6).abs() < 1e-8);
        assert_eq!(d.parameter_value(params[2])?, 0.32);
        assert_eq!(d.sheet_defaults()?.name, "Panel");
        d.undo()?;
        assert_eq!(d.sheet_defaults()?.name, "Custom");
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - 12.).abs() < 1e-7);
        d.redo()?;
        let mut restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        let set = restored.sheet_rules()?;
        let (key, rule) = set.find("Panel").unwrap();
        assert!(rule.is_used().unwrap());
        assert_eq!(rule.bend_radius().expression(), "2 * Thickness");
        restored.edit_sheet_rule(key, |r| r.thickness().set_value(0.4))?;
        assert!((restored.solid_bodies()[0].volume(1e-7).unwrap() - 24.).abs() < 1e-7);
        Ok(())
    }

    #[test]
    fn plate_rebuilds_with_thickness_and_undo() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let base = d.add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Centered)?;
        let shape = d.solid_bodies();
        assert_eq!(shape.len(), 1);
        assert!((shape[0].volume(1e-7).unwrap() - 12.).abs() < 1e-7);
        assert!((shape[0].bounding_box().min.z + 0.1).abs() < 1e-7);
        let t = d.entry_parameters(base)[0];
        d.set_parameter_expression(t, "1 mm")?;
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - 6.).abs() < 1e-7);
        d.undo()?;
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - 12.).abs() < 1e-7);
        Ok(())
    }
}
