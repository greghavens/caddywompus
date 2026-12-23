//! The machining steps of a hole template (`HoleOperationData`): which segments an operation
//! machines (`HoleGeometryIndex`), what kind of operation it is, and how its tool is chosen
//! (`ToolSelectionOptions`, `PresetSelectionOptions`).

use std::collections::BTreeSet;

use super::pmi::BadOptionalAccess;
use super::segment::{TemplateError, extract_double_attribute, stoi};
use crate::additive::fea::format_f;
use crate::xml::Element;

/// The geometry an operation index refers to (`HoleGeometryIndex::Type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum GeometryType {
    #[default]
    CircularFace = 0,
    Pocket = 1,
    /// The edge chain below a segment.
    Chain = 2,
    FaceContour = 3,
}

impl GeometryType {
    /// `getTypeAsString`: the element name.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::CircularFace => "circular_face",
            Self::Pocket => "pocket",
            Self::Chain => "chain",
            Self::FaceContour => "face_contour",
        }
    }

    /// `getTypeFromString`; any other name is refused.
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        Ok(match s {
            "circular_face" => Self::CircularFace,
            "pocket" => Self::Pocket,
            "chain" => Self::Chain,
            "face_contour" => Self::FaceContour,
            _ => {
                return Err(TemplateError::UnrecognizedEnumValue {
                    attribute: "type".into(),
                    value: s.into(),
                });
            }
        })
    }
}

/// One piece of hole geometry an operation machines.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct HoleGeometryIndex {
    /// The component (segment) index.
    pub index: i32,
    pub kind: GeometryType,
    pub segment_id: i32,
}

impl HoleGeometryIndex {
    /// `HoleGeometryIndex(index, segmentId, type)`.
    #[must_use]
    pub fn new(index: i32, segment_id: i32, kind: GeometryType) -> Self {
        Self {
            index,
            kind,
            segment_id,
        }
    }

    /// `getIndexAsString`: the index attribute's name.
    #[must_use]
    pub fn index_attribute(&self) -> &'static str {
        if self.kind == GeometryType::Chain {
            "indexBelowThis"
        } else {
            "index"
        }
    }

    /// Reads an index element: its name is the type, the index attribute is required, and
    /// from version 3 so is `segmentId` (before that the index stands for it).
    pub fn from_xml(e: &Element, version: i32) -> Result<Self, TemplateError> {
        let kind = GeometryType::from_name(&e.name)?;
        let mut g = Self {
            index: 0,
            kind,
            segment_id: 0,
        };
        let a = g.index_attribute();
        let v = e
            .get(a)
            .ok_or_else(|| TemplateError::AttributeMissing(a.into()))?;
        g.index = stoi(v)?;
        if version < 3 {
            g.segment_id = g.index;
        } else {
            let v = e
                .get("segmentId")
                .ok_or_else(|| TemplateError::AttributeMissing("segmentId".into()))?;
            g.segment_id = stoi(v)?;
        }
        Ok(g)
    }

    /// `getAsXmlElement`.
    #[must_use]
    pub fn to_xml(&self) -> Element {
        Element::new(self.kind.as_str())
            .attr(self.index_attribute(), self.index.to_string())
            .attr("segmentId", self.segment_id.to_string())
    }
}

impl PartialOrd for HoleGeometryIndex {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}

/// `operator<` orders by index, then type; the segment id takes no part, so a set keeps one
/// entry per (index, type).
impl Ord for HoleGeometryIndex {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        (self.index, self.kind).cmp(&(o.index, o.kind))
    }
}

/// How a template operation chooses its tool (`ToolSelectionOptions::ToolSelectionMethod`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum ToolSelectionMethod {
    #[default]
    SpecificTool = 0,
    ExactDiameter = 1,
    DiameterRatio = 2,
    MinMaxDiameter = 3,
    MinMaxDiameterRatio = 4,
    Tapping = 5,
    CoreDrillForThread = 6,
    CoreDrillForFormTap = 7,
}

impl ToolSelectionMethod {
    /// `toolSelectionMethodToWString`.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::SpecificTool => "specificTool",
            Self::ExactDiameter => "exactDiameter",
            Self::DiameterRatio => "diameterRatio",
            Self::MinMaxDiameter => "minMaxDiameter",
            Self::MinMaxDiameterRatio => "minMaxDiameterRatio",
            Self::Tapping => "tapping",
            Self::CoreDrillForThread => "coreDrillForThread",
            Self::CoreDrillForFormTap => "coreDrillForFormTap",
        }
    }

    /// `wStringToToolSelectionMethod`: the old names `cutTapping` and `formTapping` read as
    /// tapping and `threadMilling` as a diameter ratio.
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        Ok(match s {
            "specificTool" => Self::SpecificTool,
            "exactDiameter" => Self::ExactDiameter,
            "diameterRatio" | "threadMilling" => Self::DiameterRatio,
            "minMaxDiameter" => Self::MinMaxDiameter,
            "minMaxDiameterRatio" => Self::MinMaxDiameterRatio,
            "tapping" | "cutTapping" | "formTapping" => Self::Tapping,
            "coreDrillForThread" => Self::CoreDrillForThread,
            "coreDrillForFormTap" => Self::CoreDrillForFormTap,
            _ => {
                return Err(TemplateError::UnrecognizedEnumValue {
                    attribute: "selectionMethod".into(),
                    value: s.into(),
                });
            }
        })
    }
}

/// How the tool library's presets take part (`PresetSelectionOptions::PresetSelectionMethod`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum PresetSelectionMethod {
    #[default]
    Default = 0,
    Prefer = 1,
    Require = 2,
    Manual = 3,
}

impl PresetSelectionMethod {
    /// `presetSelectionMethodToWString`.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Default => "default",
            Self::Prefer => "prefer",
            Self::Require => "require",
            Self::Manual => "manual",
        }
    }

    /// `wStringToPresetSelectionMethod`.
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        Ok(match s {
            "default" => Self::Default,
            "prefer" => Self::Prefer,
            "require" => Self::Require,
            "manual" => Self::Manual,
            _ => {
                return Err(TemplateError::UnrecognizedEnumValue {
                    attribute: "selectionMethod".into(),
                    value: s.into(),
                });
            }
        })
    }
}

/// `PresetSelectionOptions`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PresetSelectionOptions {
    pub method: PresetSelectionMethod,
    /// The text a preset's name must contain.
    pub contains: String,
}

impl PresetSelectionOptions {
    /// `isValid`: preferring or requiring a preset needs the text.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        match self.method {
            PresetSelectionMethod::Default | PresetSelectionMethod::Manual => true,
            PresetSelectionMethod::Prefer | PresetSelectionMethod::Require => {
                !self.contains.is_empty()
            }
        }
    }
}

/// A minimum and maximum that only count when their check is on.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct CheckedRange {
    pub check: bool,
    pub minimum: Option<f64>,
    pub maximum: Option<f64>,
}

impl CheckedRange {
    /// Both bounds present, the minimum not negative, the maximum at least the minimum and
    /// (when `positive_max`) above zero, else at least zero.
    fn is_valid(&self, positive_max: bool) -> bool {
        match (self.minimum, self.maximum) {
            (Some(lo), Some(hi)) => {
                let max_ok = if positive_max { hi > 0.0 } else { hi >= 0.0 };
                lo >= 0.0 && max_ok && hi >= lo
            }
            _ => false,
        }
    }

    fn read(e: &Element, min: &str, max: &str) -> Result<Self, TemplateError> {
        if e.get(min).is_some() && e.get(max).is_some() {
            Ok(Self {
                check: true,
                minimum: Some(extract_double_attribute(e, min)?),
                maximum: Some(extract_double_attribute(e, max)?),
            })
        } else {
            Ok(Self::default())
        }
    }

    fn write(&self, e: &mut Element, min: &str, max: &str) -> Result<(), BadOptionalAccess> {
        if self.check {
            let lo = self.minimum.ok_or(BadOptionalAccess)?;
            let hi = self.maximum.ok_or(BadOptionalAccess)?;
            e.set_attr(min, format_f(lo));
            e.set_attr(max, format_f(hi));
        }
        Ok(())
    }
}

/// Which part of the tool the minimum length above the hole top is measured on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum LengthAboveTopAppliesTo {
    #[default]
    Flute = 0,
    Shoulder = 1,
}

/// `ToolSelectionOptions`: the rules a template operation's tool must meet.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ToolSelectionOptions {
    pub method: ToolSelectionMethod,
    pub exact_diameter: Option<f64>,
    pub tool_diameter_ratio: Option<f64>,
    pub search_tolerance: Option<f64>,
    pub minimum_diameter: Option<f64>,
    pub maximum_diameter: Option<f64>,
    pub minimum_diameter_ratio: Option<f64>,
    pub maximum_diameter_ratio: Option<f64>,
    pub check_minimum_length_above_top: bool,
    pub minimum_length_above_top_applies_to: LengthAboveTopAppliesTo,
    pub minimum_length_above_top_expression: String,
    pub break_through_depth: f64,
    pub drill_tip_through_bottom: bool,
    pub length_below_holder: CheckedRange,
    pub tip_angle: CheckedRange,
    pub chamfer_angle: CheckedRange,
    pub corner_radius: CheckedRange,
    pub preset: PresetSelectionOptions,
}

impl ToolSelectionOptions {
    /// `ToolSelectionOptions(method)`: everything else unset.
    #[must_use]
    pub fn new(method: ToolSelectionMethod) -> Self {
        Self {
            method,
            ..Self::default()
        }
    }

    /// `requiresThreadData`: tapping and the core drills.
    #[must_use]
    pub fn requires_thread_data(&self) -> bool {
        matches!(
            self.method,
            ToolSelectionMethod::Tapping
                | ToolSelectionMethod::CoreDrillForThread
                | ToolSelectionMethod::CoreDrillForFormTap
        )
    }

    /// `isValid`: a specific tool is always valid. Every other method needs its own values
    /// (an exact diameter above 0 with a tolerance of at least 0; a ratio above 0 with a
    /// tolerance; minimum above 0 and not above the maximum), each check that is on a
    /// consistent range, a break-through depth of at least 0 and a valid preset choice.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        use ToolSelectionMethod as M;
        let core = match self.method {
            M::SpecificTool => return true,
            M::ExactDiameter => match (self.search_tolerance, self.exact_diameter) {
                (Some(t), Some(d)) => t >= 0.0 && d > 0.0,
                _ => false,
            },
            M::DiameterRatio => match (self.tool_diameter_ratio, self.search_tolerance) {
                (Some(r), Some(t)) => r > 0.0 && t >= 0.0,
                _ => false,
            },
            M::MinMaxDiameter => match (self.minimum_diameter, self.maximum_diameter) {
                (Some(lo), Some(hi)) => lo > 0.0 && lo <= hi,
                _ => false,
            },
            M::MinMaxDiameterRatio => {
                match (self.minimum_diameter_ratio, self.maximum_diameter_ratio) {
                    (Some(lo), Some(hi)) => lo > 0.0 && lo <= hi,
                    _ => false,
                }
            }
            M::Tapping | M::CoreDrillForThread | M::CoreDrillForFormTap => true,
        };
        let range = |r: &CheckedRange, positive_max: bool| !r.check || r.is_valid(positive_max);
        core && range(&self.length_below_holder, true)
            && range(&self.tip_angle, false)
            && range(&self.chamfer_angle, false)
            && range(&self.corner_radius, false)
            && self.break_through_depth >= 0.0
            && self.preset.is_valid()
    }

    /// Reads a `toolSelection` element. `selectionMethod` is required; the old
    /// `threadMilling` becomes a ratio of 0.7 with a tolerance of 0.1 and nothing else is
    /// read. An exact diameter is optional, a ratio required for the ratio method, the
    /// tolerance required for the exact and ratio methods, both bounds required for the
    /// min/max methods. Each check is on when both its bounds are present.
    pub fn from_xml(e: &Element) -> Result<Self, TemplateError> {
        let text = e
            .get("selectionMethod")
            .ok_or_else(|| TemplateError::AttributeMissing("selectionMethod".into()))?;
        let mut t = Self::new(ToolSelectionMethod::from_name(text)?);
        if text == "threadMilling" {
            t.tool_diameter_ratio = Some(0.7);
            t.search_tolerance = Some(0.1);
            return Ok(t);
        }
        use ToolSelectionMethod as M;
        if t.method == M::ExactDiameter && e.get("exactToolDiameter").is_some() {
            t.exact_diameter = Some(extract_double_attribute(e, "exactToolDiameter")?);
        }
        if t.method == M::DiameterRatio {
            t.tool_diameter_ratio = Some(extract_double_attribute(e, "toolDiameterRatio")?);
        }
        if matches!(t.method, M::ExactDiameter | M::DiameterRatio) {
            t.search_tolerance = Some(extract_double_attribute(e, "searchTolerance")?);
        }
        if t.method == M::MinMaxDiameter {
            t.minimum_diameter = Some(extract_double_attribute(e, "minimumDiameter")?);
            t.maximum_diameter = Some(extract_double_attribute(e, "maximumDiameter")?);
        }
        if t.method == M::MinMaxDiameterRatio {
            t.minimum_diameter_ratio = Some(extract_double_attribute(e, "minimumDiameterRatio")?);
            t.maximum_diameter_ratio = Some(extract_double_attribute(e, "maximumDiameterRatio")?);
        }
        t.length_below_holder =
            CheckedRange::read(e, "minimumLengthBelowHolder", "maximumLengthBelowHolder")?;
        t.tip_angle = CheckedRange::read(e, "minimumTipAngle", "maximumTipAngle")?;
        t.chamfer_angle = CheckedRange::read(e, "minimumChamferAngle", "maximumChamferAngle")?;
        t.corner_radius = CheckedRange::read(e, "minimumCornerRadius", "maximumCornerRadius")?;
        let expr = e.get("minimumLengthAboveTopExpression");
        let applies = e.get("minimumLengthAboveTopAppliesTo");
        t.check_minimum_length_above_top = expr.is_some() && applies.is_some();
        if let (true, Some(x), Some(a)) = (t.check_minimum_length_above_top, expr, applies) {
            t.minimum_length_above_top_expression = x.to_string();
            t.minimum_length_above_top_applies_to = if a == "shoulder" {
                LengthAboveTopAppliesTo::Shoulder
            } else {
                LengthAboveTopAppliesTo::Flute
            };
        }
        if let Some(v) = e.get("drillTipThroughBottom") {
            t.drill_tip_through_bottom = v == "True";
        }
        if t.drill_tip_through_bottom && e.get("breakThroughDepth").is_some() {
            t.break_through_depth = extract_double_attribute(e, "breakThroughDepth")?;
        }
        if let Some(m) = e.get("presetSelectionMethod") {
            t.preset = PresetSelectionOptions {
                method: PresetSelectionMethod::from_name(m)?,
                contains: String::new(),
            };
            if let Some(c) = e.get("presetContains") {
                t.preset.contains = c.to_string();
            }
        }
        Ok(t)
    }

    /// `getAsFragment`: the method, each value that is set (`%f`), the minimum length above
    /// the top when checked, the drill tip flag (and the break-through depth when it is on);
    /// then, unless the tool is a specific one, each check that is on and the preset choice
    /// (its text only when not empty).
    pub fn to_xml(&self) -> Result<Element, BadOptionalAccess> {
        let mut e = Element::new("toolSelection").attr("selectionMethod", self.method.as_str());
        let values = [
            ("exactToolDiameter", self.exact_diameter),
            ("toolDiameterRatio", self.tool_diameter_ratio),
            ("searchTolerance", self.search_tolerance),
            ("minimumDiameter", self.minimum_diameter),
            ("maximumDiameter", self.maximum_diameter),
            ("minimumDiameterRatio", self.minimum_diameter_ratio),
            ("maximumDiameterRatio", self.maximum_diameter_ratio),
        ];
        for (name, v) in values {
            if let Some(v) = v {
                e.set_attr(name, format_f(v));
            }
        }
        if self.check_minimum_length_above_top {
            let a = match self.minimum_length_above_top_applies_to {
                LengthAboveTopAppliesTo::Shoulder => "shoulder",
                LengthAboveTopAppliesTo::Flute => "flute",
            };
            e.set_attr("minimumLengthAboveTopAppliesTo", a);
            e.set_attr(
                "minimumLengthAboveTopExpression",
                self.minimum_length_above_top_expression.as_str(),
            );
        }
        e.set_attr(
            "drillTipThroughBottom",
            if self.drill_tip_through_bottom {
                "True"
            } else {
                "False"
            },
        );
        if self.drill_tip_through_bottom {
            e.set_attr("breakThroughDepth", format_f(self.break_through_depth));
        }
        if self.method == ToolSelectionMethod::SpecificTool {
            return Ok(e);
        }
        self.length_below_holder.write(
            &mut e,
            "minimumLengthBelowHolder",
            "maximumLengthBelowHolder",
        )?;
        self.tip_angle
            .write(&mut e, "minimumTipAngle", "maximumTipAngle")?;
        self.chamfer_angle
            .write(&mut e, "minimumChamferAngle", "maximumChamferAngle")?;
        self.corner_radius
            .write(&mut e, "minimumCornerRadius", "maximumCornerRadius")?;
        e.set_attr("presetSelectionMethod", self.preset.method.as_str());
        if !self.preset.contains.is_empty() {
            e.set_attr("presetContains", self.preset.contains.as_str());
        }
        Ok(e)
    }
}

/// The kind of a template operation (`HoleOperationType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum HoleOperationType {
    #[default]
    Invalid = 0,
    Drill = 1,
    Bore = 2,
    Spot = 3,
    Ream = 4,
    RightTap = 5,
    LeftTap = 6,
    FlatEndMill = 7,
    MillingThread = 8,
    BoringBar = 9,
    Chamfer = 10,
    CounterBore = 11,
    Custom = 12,
}

impl HoleOperationType {
    const ALL: [Self; 13] = [
        Self::Invalid,
        Self::Drill,
        Self::Bore,
        Self::Spot,
        Self::Ream,
        Self::RightTap,
        Self::LeftTap,
        Self::FlatEndMill,
        Self::MillingThread,
        Self::BoringBar,
        Self::Chamfer,
        Self::CounterBore,
        Self::Custom,
    ];

    /// `operationTypeAsString`.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Invalid => "invalid",
            Self::Drill => "drill",
            Self::Bore => "bore",
            Self::Spot => "spot",
            Self::Ream => "ream",
            Self::RightTap => "rightTap",
            Self::LeftTap => "leftTap",
            Self::FlatEndMill => "flatEndMill",
            Self::MillingThread => "millingThread",
            Self::BoringBar => "boringBar",
            Self::Chamfer => "chamfer",
            Self::CounterBore => "counterBore",
            Self::Custom => "custom",
        }
    }

    /// `operationTypeAsEnum`; any other name is refused.
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        Self::ALL
            .into_iter()
            .find(|t| t.as_str() == s)
            .ok_or_else(|| TemplateError::UnrecognizedEnumValue {
                attribute: "operationType".into(),
                value: s.into(),
            })
    }
}

/// The version `HoleOperationData` writes (`CURRENT_HOLE_OPERATION_DATA_VERSION`).
pub const CURRENT_HOLE_OPERATION_DATA_VERSION: i32 = 6;

/// One template operation: its kind, the hole geometry it machines and its tool rules.
#[derive(Debug, Clone, PartialEq)]
pub struct HoleOperationData {
    pub valid: bool,
    pub mapping: BTreeSet<HoleGeometryIndex>,
    pub operation_type: HoleOperationType,
    pub model_radial_clearance: f64,
    pub model_axial_clearance: f64,
    /// The version it was read at.
    pub version: i32,
    pub tool_selection: ToolSelectionOptions,
}

impl Default for HoleOperationData {
    fn default() -> Self {
        Self {
            valid: false,
            mapping: BTreeSet::new(),
            operation_type: HoleOperationType::Invalid,
            model_radial_clearance: 0.0,
            model_axial_clearance: 0.0,
            version: CURRENT_HOLE_OPERATION_DATA_VERSION,
            tool_selection: ToolSelectionOptions::default(),
        }
    }
}

impl HoleOperationData {
    /// `createValidHoleOperationData`: an empty operation marked valid.
    #[must_use]
    pub fn new_valid() -> Self {
        Self {
            valid: true,
            ..Self::default()
        }
    }

    /// `isTap`.
    #[must_use]
    pub fn is_tap(&self) -> bool {
        matches!(
            self.operation_type,
            HoleOperationType::RightTap | HoleOperationType::LeftTap
        )
    }

    /// `isThread`.
    #[must_use]
    pub fn is_thread(&self) -> bool {
        self.operation_type == HoleOperationType::MillingThread
    }

    /// `checkHoleDataValidity`: a known version, a kind, valid tool rules and some geometry.
    #[must_use]
    pub fn check_hole_data_validity(&self) -> bool {
        self.version < 7
            && self.operation_type != HoleOperationType::Invalid
            && self.tool_selection.is_valid()
            && !self.mapping.is_empty()
    }

    /// `migrateLegacyToolSelection`: the tool rules of an operation written before version
    /// 2, from its kind and the old tool diameter ratio.
    pub fn migrate_legacy_tool_selection(&mut self, ratio: f64) {
        use ToolSelectionMethod as M;
        let t = &mut self.tool_selection;
        match self.operation_type {
            HoleOperationType::RightTap | HoleOperationType::LeftTap => {
                *t = ToolSelectionOptions::new(M::Tapping)
            }
            HoleOperationType::MillingThread => {
                *t = ToolSelectionOptions::new(M::DiameterRatio);
                t.tool_diameter_ratio = Some(0.7);
                t.search_tolerance = Some(0.1);
            }
            HoleOperationType::Spot => {
                *t = ToolSelectionOptions::new(M::DiameterRatio);
                t.tool_diameter_ratio = Some(1.0);
                t.search_tolerance = Some(10.0);
            }
            HoleOperationType::FlatEndMill => {
                *t = ToolSelectionOptions::new(M::MinMaxDiameterRatio);
                t.minimum_diameter_ratio = Some(0.75);
                t.maximum_diameter_ratio = Some(0.95);
            }
            _ => {
                *t = ToolSelectionOptions::new(M::DiameterRatio);
                t.tool_diameter_ratio = Some(ratio);
                t.search_tolerance = Some(if ratio <= 0.95 || 1.05 <= ratio {
                    0.5
                } else {
                    0.05
                });
            }
        }
    }

    /// `readHoleMapping`: each child element is one index (a repeat of an index and type
    /// is dropped).
    fn read_hole_mapping(&mut self, e: &Element, version: i32) -> Result<(), TemplateError> {
        for c in &e.children {
            self.mapping
                .insert(HoleGeometryIndex::from_xml(c, version)?);
        }
        Ok(())
    }

    /// Reads a `holeData` element (or a bare `holeMapping` from the first format, which is a
    /// drill). The version defaults to 1 and may not pass 6; `operationType` is required,
    /// the clearances optional; the mapping must not be empty. Operations before version 2
    /// get their tool rules from the kind (and `toolDiameterRatio`, default 1); taps before
    /// version 4 that named a tool switch to tapping. An exact-diameter rule needs its
    /// diameter, and the tool rules must be valid.
    pub fn from_xml(e: &Element) -> Result<Self, TemplateError> {
        let mut d = Self::default();
        if e.name == "holeMapping" {
            d.read_hole_mapping(e, 1)?;
            d.operation_type = HoleOperationType::Drill;
        } else if e.name == "holeData" {
            d.version = match e.get("version") {
                Some(v) => stoi(v)?,
                None => 1,
            };
            if d.version > CURRENT_HOLE_OPERATION_DATA_VERSION {
                return Err(TemplateError::Invalid(
                    "The persisted version of this template's hole data is newer than the most recent version supported."
                        .into(),
                ));
            }
            let t = e
                .get("operationType")
                .ok_or_else(|| TemplateError::AttributeMissing("operationType".into()))?;
            d.operation_type = HoleOperationType::from_name(t)?;
            if e.get("modelRadialClearance").is_some() {
                d.model_radial_clearance = extract_double_attribute(e, "modelRadialClearance")?;
            }
            if e.get("modelAxialClearance").is_some() {
                d.model_axial_clearance = extract_double_attribute(e, "modelAxialClearance")?;
            }
            for c in &e.children {
                match c.name.as_str() {
                    "holeMapping" => d.read_hole_mapping(c, d.version)?,
                    "toolSelection" => d.tool_selection = ToolSelectionOptions::from_xml(c)?,
                    _ => {}
                }
            }
            if d.mapping.is_empty() {
                return Err(TemplateError::AttributeMissing("holeMapping".into()));
            }
            if d.version < 2 {
                let ratio = if e.get("toolDiameterRatio").is_some() {
                    extract_double_attribute(e, "toolDiameterRatio")?
                } else {
                    1.0
                };
                d.migrate_legacy_tool_selection(ratio);
            }
            if d.version < 4
                && d.is_tap()
                && d.tool_selection.method != ToolSelectionMethod::SpecificTool
            {
                d.tool_selection = ToolSelectionOptions::new(ToolSelectionMethod::Tapping);
            }
        }
        if d.tool_selection.method == ToolSelectionMethod::ExactDiameter
            && d.tool_selection.exact_diameter.is_none()
        {
            return Err(TemplateError::AttributeMissing("exactToolDiameter".into()));
        }
        if !d.tool_selection.is_valid() {
            return Err(TemplateError::Invalid(
                "Invalid tool selection options".into(),
            ));
        }
        d.valid = true;
        Ok(d)
    }

    /// `getAsFragment`: a `holeData` element at the current version with the kind, both
    /// clearances (`%f`), the tool rules and the mapping.
    pub fn to_xml(&self) -> Result<Element, BadOptionalAccess> {
        let mut mapping = Element::new("holeMapping");
        for g in &self.mapping {
            mapping = mapping.child(g.to_xml());
        }
        Ok(Element::new("holeData")
            .attr("operationType", self.operation_type.as_str())
            .attr("version", CURRENT_HOLE_OPERATION_DATA_VERSION.to_string())
            .attr(
                "modelRadialClearance",
                format_f(self.model_radial_clearance),
            )
            .attr("modelAxialClearance", format_f(self.model_axial_clearance))
            .child(self.tool_selection.to_xml()?)
            .child(mapping))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geometry_indices_order_by_index_then_type() {
        let a = HoleGeometryIndex::new(1, 9, GeometryType::CircularFace);
        let b = HoleGeometryIndex::new(1, 2, GeometryType::Chain);
        let c = HoleGeometryIndex::new(0, 5, GeometryType::Chain);
        let mut s: BTreeSet<_> = [a, b, c].into_iter().collect();
        assert_eq!(s.iter().copied().collect::<Vec<_>>(), vec![c, a, b]);
        // The segment id takes no part in the order, so a second entry is dropped.
        assert!(!s.insert(HoleGeometryIndex::new(1, 77, GeometryType::CircularFace)));
        assert_ne!(a, HoleGeometryIndex::new(1, 77, GeometryType::CircularFace));
    }

    #[test]
    fn a_chain_index_writes_index_below_this() {
        let e = HoleGeometryIndex::new(3, 4, GeometryType::Chain).to_xml();
        assert_eq!(e.name, "chain");
        assert_eq!(e.get("indexBelowThis"), Some("3"));
        let old = Element::new("chain").attr("indexBelowThis", "3");
        assert_eq!(HoleGeometryIndex::from_xml(&old, 2).unwrap().segment_id, 3);
        assert_eq!(
            HoleGeometryIndex::from_xml(&old, 3),
            Err(TemplateError::AttributeMissing("segmentId".into()))
        );
    }

    #[test]
    fn tool_rules_validate_by_method() {
        let mut t = ToolSelectionOptions::new(ToolSelectionMethod::DiameterRatio);
        assert!(!t.is_valid());
        t.tool_diameter_ratio = Some(1.0);
        t.search_tolerance = Some(0.05);
        assert!(t.is_valid());
        t.tip_angle = CheckedRange {
            check: true,
            minimum: Some(120.0),
            maximum: Some(90.0),
        };
        assert!(!t.is_valid());
        t.tip_angle.maximum = Some(140.0);
        assert!(t.is_valid());
        t.preset.method = PresetSelectionMethod::Require;
        assert!(!t.is_valid());
        assert!(ToolSelectionOptions::new(ToolSelectionMethod::SpecificTool).is_valid());
    }

    #[test]
    fn old_thread_milling_reads_as_a_ratio() {
        let e = Element::new("toolSelection").attr("selectionMethod", "threadMilling");
        let t = ToolSelectionOptions::from_xml(&e).unwrap();
        assert_eq!(t.method, ToolSelectionMethod::DiameterRatio);
        assert_eq!(
            (t.tool_diameter_ratio, t.search_tolerance),
            (Some(0.7), Some(0.1))
        );
    }

    #[test]
    fn an_operation_round_trips() {
        let mut d = HoleOperationData::new_valid();
        d.operation_type = HoleOperationType::FlatEndMill;
        d.mapping
            .insert(HoleGeometryIndex::new(0, 0, GeometryType::CircularFace));
        d.tool_selection = ToolSelectionOptions::new(ToolSelectionMethod::MinMaxDiameterRatio);
        d.tool_selection.minimum_diameter_ratio = Some(0.501);
        d.tool_selection.maximum_diameter_ratio = Some(0.85);
        let e = d.to_xml().unwrap();
        assert_eq!(e.get("version"), Some("6"));
        assert_eq!(e.children[0].get("minimumDiameterRatio"), Some("0.501000"));
        assert_eq!(e.children[0].get("presetSelectionMethod"), Some("default"));
        let back = HoleOperationData::from_xml(&e).unwrap();
        assert_eq!(back, d);
        assert!(back.check_hole_data_validity());
    }

    #[test]
    fn an_operation_needs_geometry_and_a_known_version() {
        let e = Element::new("holeData").attr("operationType", "drill");
        assert_eq!(
            HoleOperationData::from_xml(&e),
            Err(TemplateError::AttributeMissing("holeMapping".into()))
        );
        let e = Element::new("holeData")
            .attr("version", "7")
            .attr("operationType", "drill");
        assert!(matches!(
            HoleOperationData::from_xml(&e),
            Err(TemplateError::Invalid(_))
        ));
    }

    #[test]
    fn first_format_operations_get_rules_from_their_kind() {
        let map =
            Element::new("holeMapping").child(Element::new("circular_face").attr("index", "0"));
        let e = Element::new("holeData")
            .attr("operationType", "spot")
            .child(map.clone());
        let d = HoleOperationData::from_xml(&e).unwrap();
        assert_eq!(d.tool_selection.method, ToolSelectionMethod::DiameterRatio);
        assert_eq!(d.tool_selection.search_tolerance, Some(10.0));
        let e = Element::new("holeData")
            .attr("operationType", "drill")
            .attr("toolDiameterRatio", "0.5")
            .child(map);
        let d = HoleOperationData::from_xml(&e).unwrap();
        assert_eq!(
            (
                d.tool_selection.tool_diameter_ratio,
                d.tool_selection.search_tolerance
            ),
            (Some(0.5), Some(0.5))
        );
    }
}
