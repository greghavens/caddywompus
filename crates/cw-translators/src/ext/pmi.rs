//! `atf_pmi3da_extension_data` (§5.3): semantic PMI (a registry of PMI objects keyed by
//! id) and the STEP writer's validation rules.

use std::collections::BTreeMap;

use cw_math::{Matrix4, Point3};

use serde_json::{Map as JsonMap, Value as Json, json};

use crate::atf::extension::ExtensionData;
use crate::error::{Result, TranslatorError};
use crate::units::AtfUnit;

/// A measure: a nominal value and its unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Measure {
    /// `NominalValue`.
    pub nominal: f64,
    /// `Unit` (none for a count or ratio).
    pub unit: Option<AtfUnit>,
}

impl Measure {
    /// A length measure.
    #[must_use]
    pub const fn length(nominal: f64, unit: AtfUnit) -> Self {
        Self {
            nominal,
            unit: Some(unit),
        }
    }

    /// True when the unit is a length unit.
    #[must_use]
    pub fn is_length(&self) -> bool {
        self.unit.is_some_and(AtfUnit::is_length)
    }
}

/// A plus/minus tolerance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlusMinusTolerance {
    /// Lower bound (signed).
    pub lower: f64,
    /// Upper bound (signed).
    pub upper: f64,
}

/// `MeasureWithTolerance`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeasureWithTolerance {
    /// `Value`.
    pub value: Measure,
    /// `Tolerance`.
    pub tolerance: Option<PlusMinusTolerance>,
}

/// The 15 geometric tolerance characteristics.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ToleranceCharacteristic {
    /// Angularity.
    Angularity,
    /// Circular runout.
    CircularRunout,
    /// Coaxiality.
    Coaxiality,
    /// Concentricity.
    Concentricity,
    /// Cylindricity.
    Cylindricity,
    /// Flatness.
    Flatness,
    /// Line profile.
    LineProfile,
    /// Parallelism.
    Parallelism,
    /// Perpendicularity.
    Perpendicularity,
    /// Position.
    Position,
    /// Roundness.
    Roundness,
    /// Straightness.
    Straightness,
    /// Surface profile.
    SurfaceProfile,
    /// Symmetry.
    Symmetry,
    /// Total runout.
    TotalRunout,
}

impl ToleranceCharacteristic {
    /// Every characteristic.
    pub const ALL: [Self; 15] = [
        Self::Angularity,
        Self::CircularRunout,
        Self::Coaxiality,
        Self::Concentricity,
        Self::Cylindricity,
        Self::Flatness,
        Self::LineProfile,
        Self::Parallelism,
        Self::Perpendicularity,
        Self::Position,
        Self::Roundness,
        Self::Straightness,
        Self::SurfaceProfile,
        Self::Symmetry,
        Self::TotalRunout,
    ];

    /// The ISO 10303 entity name of the characteristic.
    #[must_use]
    pub const fn step_entity(self) -> &'static str {
        match self {
            Self::Angularity => "ANGULARITY_TOLERANCE",
            Self::CircularRunout => "CIRCULAR_RUNOUT_TOLERANCE",
            Self::Coaxiality => "COAXIALITY_TOLERANCE",
            Self::Concentricity => "CONCENTRICITY_TOLERANCE",
            Self::Cylindricity => "CYLINDRICITY_TOLERANCE",
            Self::Flatness => "FLATNESS_TOLERANCE",
            Self::LineProfile => "LINE_PROFILE_TOLERANCE",
            Self::Parallelism => "PARALLELISM_TOLERANCE",
            Self::Perpendicularity => "PERPENDICULARITY_TOLERANCE",
            Self::Position => "POSITION_TOLERANCE",
            Self::Roundness => "ROUNDNESS_TOLERANCE",
            Self::Straightness => "STRAIGHTNESS_TOLERANCE",
            Self::SurfaceProfile => "SURFACE_PROFILE_TOLERANCE",
            Self::Symmetry => "SYMMETRY_TOLERANCE",
            Self::TotalRunout => "TOTAL_RUNOUT_TOLERANCE",
        }
    }

    /// True for the characteristics that have a projected-tolerance-zone variant.
    #[must_use]
    pub const fn has_projected_variant(self) -> bool {
        matches!(
            self,
            Self::Angularity | Self::Parallelism | Self::Perpendicularity | Self::Position
        )
    }
}

/// The tolerance-zone forms (ISO 10303-1101 literals).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ToleranceZoneForm {
    /// `cylindrical or circular`.
    CylindricalOrCircular,
    /// `spherical`.
    Spherical,
    /// `within a circle`.
    WithinACircle,
    /// `between two concentric circles`.
    BetweenTwoConcentricCircles,
    /// `between two equidistant curves`.
    BetweenTwoEquidistantCurves,
    /// `within a cylinder`.
    WithinACylinder,
    /// `between two coaxial cylinders`.
    BetweenTwoCoaxialCylinders,
    /// `between two equidistant surfaces`.
    BetweenTwoEquidistantSurfaces,
    /// `non uniform`.
    NonUniform,
}

impl ToleranceZoneForm {
    /// The literal.
    #[must_use]
    pub const fn literal(self) -> &'static str {
        match self {
            Self::CylindricalOrCircular => "cylindrical or circular",
            Self::Spherical => "spherical",
            Self::WithinACircle => "within a circle",
            Self::BetweenTwoConcentricCircles => "between two concentric circles",
            Self::BetweenTwoEquidistantCurves => "between two equidistant curves",
            Self::WithinACylinder => "within a cylinder",
            Self::BetweenTwoCoaxialCylinders => "between two coaxial cylinders",
            Self::BetweenTwoEquidistantSurfaces => "between two equidistant surfaces",
            Self::NonUniform => "non uniform",
        }
    }
}

/// The dimensioning standards the STEP writer names.
pub const DIMENSIONING_STANDARDS: [&str; 7] = [
    "ASME Y14.5",
    "ASME Y14.5-2009",
    "ASME Y14.5M-1994",
    "ISO 1101",
    "ASME Y14.41",
    "ASME Y14.41-2003",
    "ISO 16792",
];

/// The kind of a tolerance-zone area unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AreaUnitKind {
    /// Square (code 2).
    Square,
    /// Circular (code 0).
    Circular,
    /// Rectangular (code 1; needs both sizes).
    Rectangular,
}

impl AreaUnitKind {
    /// The kind's code: circular 0, rectangular 1, square 2.
    #[must_use]
    pub const fn code(self) -> i32 {
        match self {
            Self::Circular => 0,
            Self::Rectangular => 1,
            Self::Square => 2,
        }
    }

    /// The kind of a code: 0 circular, 1 rectangular, any other square.
    #[must_use]
    pub const fn from_code(code: i32) -> Self {
        match code {
            0 => Self::Circular,
            1 => Self::Rectangular,
            _ => Self::Square,
        }
    }
}

/// An area unit of a geometric tolerance (unit-basis tolerance).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AreaUnit {
    /// The kind.
    pub kind: AreaUnitKind,
    /// The first size.
    pub size: Option<Measure>,
    /// The second size (rectangular).
    pub second_size: Option<Measure>,
}

/// `ProjectedToleranceZone`.
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectedToleranceZone {
    /// `ProjectedLength`.
    pub length: Option<Measure>,
    /// `ProjectionOriginId`.
    pub origin_id: String,
}

/// `GeometricTolerance` and its datum-referencing and projected variants.
#[derive(Clone, Debug, PartialEq)]
pub struct GeometricTolerance {
    /// The characteristic.
    pub characteristic: ToleranceCharacteristic,
    /// `Magnitude`.
    pub magnitude: Option<Measure>,
    /// `MaxUpper`.
    pub max_upper: Option<Measure>,
    /// `Displacement`.
    pub displacement: Option<Measure>,
    /// `LengthUnit` (unit-basis length).
    pub length_unit: Option<Measure>,
    /// `AreaUnit`.
    pub area_unit: Option<AreaUnit>,
    /// `ToleranceZoneForm`.
    pub zone_form: Option<ToleranceZoneForm>,
    /// The projected tolerance zone.
    pub projected: Option<ProjectedToleranceZone>,
    /// `TolerancedId`: the toleranced shape aspect.
    pub toleranced_id: String,
    /// The datum system references.
    pub datum_references: Vec<String>,
}

/// `PBPathWithSubEntId`: a B-Rep sub-entity (a face) named by the path of ids leading
/// to its body (the body node's persistent id last) and its sub-entity id within the
/// body (the body node's `sub_entities` table).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SubEntityRef {
    /// The id path to the body.
    pub path: Vec<String>,
    /// The sub-entity id.
    pub sub_entity_id: String,
}

impl SubEntityRef {
    fn to_json(&self) -> Json {
        let mut o = JsonMap::new();
        if !self.path.is_empty() {
            o.insert("path".into(), json!({ "id": self.path }));
        }
        if !self.sub_entity_id.is_empty() {
            o.insert("subEntityId".into(), json!(self.sub_entity_id));
        }
        Json::Object(o)
    }

    fn from_json(v: &Json) -> Self {
        Self {
            path: v
                .pointer("/path/id")
                .and_then(Json::as_array)
                .map(|a| {
                    a.iter()
                        .filter_map(Json::as_str)
                        .map(str::to_string)
                        .collect()
                })
                .unwrap_or_default(),
            sub_entity_id: v
                .get("subEntityId")
                .and_then(Json::as_str)
                .unwrap_or_default()
                .to_string(),
        }
    }
}

/// The semantic PMI object kinds (the subset carried locally).
#[derive(Clone, Debug, PartialEq)]
pub enum PmiObjectKind {
    /// `ShapeAspect`: B-Rep sub-entity references.
    ShapeAspect {
        /// The referenced B-Rep sub-entities.
        items: Vec<SubEntityRef>,
        /// `IsWholeComponent`.
        whole_component: bool,
    },
    /// `Datum`.
    Datum {
        /// `DatumID` (the label).
        label: String,
        /// `TargetDatumFeatureId`.
        feature_id: String,
    },
    /// `DatumFeature`.
    DatumFeature {
        /// The shape aspect the feature sits on.
        target_id: String,
    },
    /// `DimensionalSize`.
    DimensionalSize {
        /// The dimensional-size subtype code (0–12), when set.
        subtype: Option<i32>,
        /// `TargetId`.
        target_id: String,
        /// `Value`.
        value: MeasureWithTolerance,
    },
    /// `DimensionalLocation`.
    DimensionalLocation {
        /// The linear-distance subtype code (1–9), when set.
        subtype: Option<i32>,
        /// `RelatingTargetId`.
        relating_id: String,
        /// `RelatedTargetId`.
        related_id: String,
        /// `Value`.
        value: MeasureWithTolerance,
        /// True when the location sits in a hole-feature pattern.
        in_hole_pattern: bool,
    },
    /// A geometric tolerance.
    GeometricTolerance(GeometricTolerance),
    /// `SurfaceTexture`.
    SurfaceTexture {
        /// `Roughness`.
        roughness: Option<Measure>,
        /// `TargetId`.
        target_id: String,
    },
    /// `GeneralNote`: sub-item ids.
    GeneralNote {
        /// The note items.
        items: Vec<String>,
    },
    /// `SimpleNote`.
    SimpleNote {
        /// `Value`.
        text: String,
        /// `NoteTargetId`.
        target_id: String,
        /// The anchor.
        anchor: Point3,
    },
}

impl PmiObjectKind {
    /// The class name of the kind.
    #[must_use]
    pub fn label(&self) -> &'static str {
        match self {
            Self::ShapeAspect { .. } => "ShapeAspect",
            Self::Datum { .. } => "Datum",
            Self::DatumFeature { .. } => "DatumFeature",
            Self::DimensionalSize { .. } => "DimensionalSize",
            Self::DimensionalLocation { .. } => "DimensionalLocation",
            Self::GeometricTolerance(_) => "GeometricTolerance",
            Self::SurfaceTexture { .. } => "SurfaceTexture",
            Self::GeneralNote { .. } => "GeneralNote",
            Self::SimpleNote { .. } => "SimpleNote",
        }
    }
}

/// A PMI object (`PMIBase`: id, name, description, attributes).
#[derive(Clone, Debug, PartialEq)]
pub struct PmiObject {
    /// `Id`.
    pub id: String,
    /// `Name`.
    pub name: String,
    /// `Description`.
    pub description: String,
    /// `AddAttribute`/`QueryAttribute` pairs.
    pub attributes: Vec<(String, String)>,
    /// The object.
    pub kind: PmiObjectKind,
}

/// `SemanticExtensionData`: the registry of PMI objects keyed by id.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SemanticExtensionData {
    objects: BTreeMap<String, PmiObject>,
}

impl SemanticExtensionData {
    /// `AddObject` (replaces an object with the same id).
    pub fn add_object(&mut self, object: PmiObject) {
        self.objects.insert(object.id.clone(), object);
    }

    /// `QueryObject`.
    #[must_use]
    pub fn query_object(&self, id: &str) -> Option<&PmiObject> {
        self.objects.get(id)
    }

    /// Every object in id order.
    pub fn objects(&self) -> impl Iterator<Item = &PmiObject> {
        self.objects.values()
    }

    fn ids(&self, f: impl Fn(&PmiObjectKind) -> bool) -> Vec<String> {
        self.objects
            .values()
            .filter(|o| f(&o.kind))
            .map(|o| o.id.clone())
            .collect()
    }

    /// `ShapeAspectIds`: shape aspects, datums and datum features.
    #[must_use]
    pub fn shape_aspect_ids(&self) -> Vec<String> {
        self.ids(|k| {
            matches!(
                k,
                PmiObjectKind::ShapeAspect { .. }
                    | PmiObjectKind::Datum { .. }
                    | PmiObjectKind::DatumFeature { .. }
            )
        })
    }

    /// `DimensionalSizeIds`.
    #[must_use]
    pub fn dimensional_size_ids(&self) -> Vec<String> {
        self.ids(|k| matches!(k, PmiObjectKind::DimensionalSize { .. }))
    }

    /// `DimensionalLocationIds`.
    #[must_use]
    pub fn dimensional_location_ids(&self) -> Vec<String> {
        self.ids(|k| matches!(k, PmiObjectKind::DimensionalLocation { .. }))
    }

    /// `GeometricToleranceIds`.
    #[must_use]
    pub fn geometric_tolerance_ids(&self) -> Vec<String> {
        self.ids(|k| matches!(k, PmiObjectKind::GeometricTolerance(_)))
    }

    /// `SimpleNoteIds`.
    #[must_use]
    pub fn simple_note_ids(&self) -> Vec<String> {
        self.ids(|k| matches!(k, PmiObjectKind::SimpleNote { .. }))
    }

    /// `GeneralNoteIds`.
    #[must_use]
    pub fn general_note_ids(&self) -> Vec<String> {
        self.ids(|k| matches!(k, PmiObjectKind::GeneralNote { .. }))
    }

    /// `SurfaceTextureIds`.
    #[must_use]
    pub fn surface_texture_ids(&self) -> Vec<String> {
        self.ids(|k| matches!(k, PmiObjectKind::SurfaceTexture { .. }))
    }
}

/// The protobuf package of the semantic PMI messages.
pub const PMI_PACKAGE: &str = "ATF.PMI3DAExtensionData";
/// The type-URL host the writer uses (readers accept any host).
pub const TYPE_URL_HOST: &str = "type.googleapis.com";

impl ToleranceCharacteristic {
    /// The message name of the plain tolerance (`PBFlatnessTolerance`, ...).
    #[must_use]
    pub fn message_name(self) -> String {
        let n = self.step_entity().trim_end_matches("_TOLERANCE");
        let mut s = String::from("PB");
        for w in n.split('_') {
            let mut c = w.chars();
            if let Some(f) = c.next() {
                s.push(f);
                s.extend(c.flat_map(char::to_lowercase));
            }
        }
        s.push_str("Tolerance");
        s
    }

    /// True for the kinds whose message carries datum references (all but flatness,
    /// roundness, straightness and cylindricity).
    #[must_use]
    pub const fn takes_datums(self) -> bool {
        !matches!(
            self,
            Self::Flatness | Self::Roundness | Self::Straightness | Self::Cylindricity
        )
    }
}

impl ToleranceZoneForm {
    /// Every form in code order (0–8).
    pub const ALL: [Self; 9] = [
        Self::CylindricalOrCircular,
        Self::Spherical,
        Self::WithinACircle,
        Self::BetweenTwoConcentricCircles,
        Self::BetweenTwoEquidistantCurves,
        Self::WithinACylinder,
        Self::BetweenTwoCoaxialCylinders,
        Self::BetweenTwoEquidistantSurfaces,
        Self::NonUniform,
    ];
}

fn type_url(message: &str) -> String {
    format!("{TYPE_URL_HOST}/{PMI_PACKAGE}.{message}")
}

/// The message name of an `Any`'s type URL: the part after the last `/`, without the
/// package; `None` for a URL without a host or outside the package.
fn any_message(v: &Json) -> Option<&str> {
    let url = v.get("@type")?.as_str()?;
    let (host, full) = url.rsplit_once('/')?;
    if host.is_empty() {
        return None;
    }
    full.strip_prefix(PMI_PACKAGE)?.strip_prefix('.')
}

fn id_ref(id: &str) -> Json {
    json!({ "id": id })
}

fn read_id(v: Option<&Json>) -> String {
    v.and_then(|x| x.get("id"))
        .and_then(Json::as_str)
        .unwrap_or_default()
        .to_string()
}

/// A double as the protobuf JSON printer writes it: whole values without a fraction.
fn num(x: f64) -> Json {
    if x.fract() == 0.0 && x.abs() < 1e15 {
        json!(x as i64)
    } else {
        json!(x)
    }
}

/// `ATFX.PBUnitType` value names by code.
const UNIT_NAMES: [&str; 56] = [
    "NULL",
    "YOTTAMETER",
    "ZETTAMETER",
    "EXAMETER",
    "PETAMETER",
    "TERAMETER",
    "GIGAMETER",
    "MEGAMETER",
    "KILOMETER",
    "HECTOMETER",
    "DECAMETER",
    "METER",
    "DECIMETER",
    "CENTIMETER",
    "MILLIMETER",
    "MICROMETER",
    "NANOMETER",
    "PICOMETER",
    "FEMTOMETER",
    "ATTOMETER",
    "ZEPTOMETER",
    "YOCTOMETER",
    "PRINTERPOINT",
    "PRINTERPICA",
    "NAUTICALMILE",
    "ASTRONOMICAL",
    "LIGHTYEARS",
    "PARSECS",
    "INCH",
    "MIL",
    "MICROINCH",
    "FOOT",
    "YARD",
    "MILE",
    "RADIAN",
    "DEGREE",
    "MILLIGRAM",
    "GRAM",
    "KILOGRAM",
    "TONNE",
    "POUND",
    "OUNCE",
    "SLUG",
    "TON",
    "MILLISECOND",
    "SECOND",
    "MINUTE",
    "HOUR",
    "DAY",
    "WEEK",
    "YEAR",
    "ANGSTROM",
    "USSURVEYINCH",
    "USSURVEYFOOT",
    "USSURVEYYARD",
    "USSURVEYMILE",
];

/// `PBDimensionalSizeSubtypeEnum` value names by code.
const SIZE_SUBTYPE_NAMES: [&str; 14] = [
    "kDimensionalSizeSubtype_CurveLength",
    "kDimensionalSizeSubtype_Diameter",
    "kDimensionalSizeSubtype_SphericalDiameter",
    "kDimensionalSizeSubtype_Radius",
    "kDimensionalSizeSubtype_SphericalRadius",
    "kDimensionalSizeSubtype_ToroidalMinorDiameter",
    "kDimensionalSizeSubtype_ToroidalMajorDiameter",
    "kDimensionalSizeSubtype_ToroidalMinorRadius",
    "kDimensionalSizeSubtype_ToroidalMajorRadius",
    "kDimensionalSizeSubtype_ToroidalHighMajorDiameter",
    "kDimensionalSizeSubtype_ToroidalLowMajorDiameter",
    "kDimensionalSizeSubtype_ToroidalHighMajorRadius",
    "kDimensionalSizeSubtype_ToroidalLowMajorRadius",
    "kDimensionalSizeSubtype_Thickness",
];

/// `PBLinearDistanceSubtypeEnum` value names by code.
const LOCATION_SUBTYPE_NAMES: [&str; 10] = [
    "kLinearDistanceSubtype_LinearDistance",
    "kLinearDistanceSubtype_LinearDistanceCenterOuter",
    "kLinearDistanceSubtype_LinearDistanceCenterInner",
    "kLinearDistanceSubtype_LinearDistanceOuterCenter",
    "kLinearDistanceSubtype_LinearDistanceOuterOuter",
    "kLinearDistanceSubtype_LinearDistanceOuterInner",
    "kLinearDistanceSubtype_LinearDistanceInnerCenter",
    "kLinearDistanceSubtype_LinearDistanceInnerOuter",
    "kLinearDistanceSubtype_LinearDistanceInnerInner",
    "kLinearDistanceSubtype_CurvedDistance",
];

/// `PBToleranceZoneFormTypeEnum` value names by code (the last is `Unknown`).
const ZONE_FORM_NAMES: [&str; 10] = [
    "kToleranceZoneFormType_Diameter",
    "kToleranceZoneFormType_SphericalDiameter",
    "kToleranceZoneFormType_WithinACircle",
    "kToleranceZoneFormType_BetweenTwoConcentricCircles",
    "kToleranceZoneFormType_BetweenTwoEquidistantCurves",
    "kToleranceZoneFormType_WithinACylinder",
    "kToleranceZoneFormType_BetweenTwoCoaxialCylinders",
    "kToleranceZoneFormType_BetweenTwoEquidistantSurfaces",
    "kToleranceZoneFormType_NonUniform",
    "kToleranceZoneFormType_Unknown",
];

/// `PBAreaUnitTypeEnum` value names by code.
const AREA_UNIT_NAMES: [&str; 3] = [
    "kAreaUnitType_Circular",
    "kAreaUnitType_Rectangular",
    "kAreaUnitType_Square",
];

/// An enumeration value as the printer writes it: its name, or the number when the
/// code has no name.
fn enum_json(names: &[&str], code: i32) -> Json {
    usize::try_from(code)
        .ok()
        .and_then(|i| names.get(i))
        .map_or_else(|| json!(code), |n| json!(n))
}

/// An enumeration value as the parser reads it: a name of the list or a number.
fn read_enum(names: &[&str], v: Option<&Json>) -> Option<i32> {
    let v = v?;
    if let Some(n) = v.as_i64() {
        return i32::try_from(n).ok();
    }
    let name = v.as_str()?;
    names
        .iter()
        .position(|n| *n == name)
        .and_then(|i| i32::try_from(i).ok())
}

/// `PBMeasure`: `nominalValue` and `unit`, defaults left out.
fn measure_json(m: &Measure) -> Json {
    let mut o = JsonMap::new();
    if m.nominal != 0.0 {
        o.insert("nominalValue".into(), num(m.nominal));
    }
    let code = m.unit.map_or(0, AtfUnit::code);
    if code != 0 {
        o.insert("unit".into(), enum_json(&UNIT_NAMES, code));
    }
    Json::Object(o)
}

fn read_measure(v: Option<&Json>) -> Option<Measure> {
    let v = v?;
    Some(Measure {
        nominal: v.get("nominalValue").and_then(Json::as_f64).unwrap_or(0.0),
        unit: read_enum(&UNIT_NAMES, v.get("unit")).and_then(AtfUnit::from_code),
    })
}

/// `PBMeasureWithTolerance`: `value` (1) and the plus/minus `tolerance` (6) with its
/// `bounds`.
fn mwt_json(m: &MeasureWithTolerance) -> Json {
    let mut o = JsonMap::new();
    o.insert("value".into(), measure_json(&m.value));
    if let Some(t) = m.tolerance {
        let bound = |x: f64| {
            measure_json(&Measure {
                nominal: x,
                unit: m.value.unit,
            })
        };
        o.insert(
            "tolerance".into(),
            json!({ "bounds": { "lowerBound": bound(t.lower), "upperBound": bound(t.upper) } }),
        );
    }
    Json::Object(o)
}

fn read_mwt(v: Option<&Json>) -> MeasureWithTolerance {
    let value = read_measure(v.and_then(|x| x.get("value"))).unwrap_or(Measure {
        nominal: 0.0,
        unit: None,
    });
    let b = v.and_then(|x| x.pointer("/tolerance/bounds"));
    // Both bounds must be present.
    let tolerance = b.and_then(|b| {
        let lo = read_measure(b.get("lowerBound"))?;
        let hi = read_measure(b.get("upperBound"))?;
        Some(PlusMinusTolerance {
            lower: lo.nominal,
            upper: hi.nominal,
        })
    });
    MeasureWithTolerance { value, tolerance }
}

/// `ATFX.PBMatrix3d` of a placement at a point: the 16 elements row by row, the
/// translation in the last column.
fn placement_json(p: Point3) -> Json {
    let e = [
        1.0, 0.0, 0.0, p.x, 0.0, 1.0, 0.0, p.y, 0.0, 0.0, 1.0, p.z, 0.0, 0.0, 0.0, 1.0,
    ];
    json!({ "element": e.iter().map(|x| num(*x)).collect::<Vec<_>>() })
}

/// The translation of an `ATFX.PBMatrix3d` (elements 3, 7 and 11); the origin unless
/// all 16 elements are there.
fn read_placement(v: Option<&Json>) -> Point3 {
    let e: Vec<f64> = v
        .and_then(|x| x.get("element"))
        .and_then(Json::as_array)
        .map(|a| a.iter().map(|x| x.as_f64().unwrap_or(0.0)).collect())
        .unwrap_or_default();
    if e.len() == 16 {
        Point3::new(e[3], e[7], e[11])
    } else {
        Point3::new(0.0, 0.0, 0.0)
    }
}

/// The base part (`PBPMIBase`): `id`, `name`, `description`, the `pmiPlaceholder` of a
/// note and the `attributes` map of variants; `extra` adds boolean attributes.
fn base_json(o: &PmiObject, anchor: Option<Point3>, extra: &[(&str, bool)]) -> Json {
    let mut b = JsonMap::new();
    for (k, v) in [
        ("id", &o.id),
        ("name", &o.name),
        ("description", &o.description),
    ] {
        if !v.is_empty() {
            b.insert(k.into(), json!(v));
        }
    }
    if let Some(p) = anchor {
        b.insert(
            "pmiPlaceholder".into(),
            json!({ "placement": placement_json(p) }),
        );
    }
    let mut attrs = JsonMap::new();
    for (k, v) in &o.attributes {
        attrs.insert(k.clone(), json!({ "aStringValue": v }));
    }
    for (k, v) in extra {
        if *v {
            attrs.insert((*k).into(), json!({ "boolValue": true }));
        }
    }
    if !attrs.is_empty() {
        b.insert("attributes".into(), Json::Object(attrs));
    }
    Json::Object(b)
}

/// The attribute of an object that records a boolean of the local model.
const WHOLE_COMPONENT_ATTRIBUTE: &str = "isWholeComponent";
/// The attribute marking a dimensional location inside a hole-feature pattern.
const HOLE_PATTERN_ATTRIBUTE: &str = "inHolePattern";

struct Base {
    object: PmiObject,
    anchor: Point3,
    flags: Vec<String>,
}

fn read_base(v: Option<&Json>, key: &str) -> Base {
    let s = |k: &str| {
        v.and_then(|x| x.get(k))
            .and_then(Json::as_str)
            .unwrap_or_default()
            .to_string()
    };
    let mut attributes = Vec::new();
    let mut flags = Vec::new();
    if let Some(a) = v
        .and_then(|x| x.get("attributes"))
        .and_then(Json::as_object)
    {
        for (k, val) in a {
            if let Some(t) = val.get("aStringValue").and_then(Json::as_str) {
                attributes.push((k.clone(), t.to_string()));
            } else if val.get("boolValue").and_then(Json::as_bool) == Some(true) {
                flags.push(k.clone());
            }
        }
    }
    let anchor = read_placement(v.and_then(|x| x.pointer("/pmiPlaceholder/placement")));
    let id = s("id");
    Base {
        object: PmiObject {
            id: if id.is_empty() { key.to_string() } else { id },
            name: s("name"),
            description: s("description"),
            attributes,
            kind: PmiObjectKind::GeneralNote { items: Vec::new() },
        },
        anchor,
        flags,
    }
}

/// `PBGeometricTolerance` and the kind message around it: the plain kinds hold it as
/// `geometricTolerance`, the datum-referencing ones inside
/// `geometricToleranceWithDatumReference` with its `references`, and a projected variant
/// holds the kind message as `tolerance` beside its `projectedToleranceZone`.
fn tolerance_json(o: &PmiObject, g: &GeometricTolerance) -> Json {
    let mut gt = JsonMap::new();
    gt.insert("pmiBase".into(), base_json(o, None, &[]));
    if let Some(m) = &g.length_unit {
        gt.insert("lengthUnit".into(), measure_json(m));
    }
    if let Some(a) = &g.area_unit {
        let mut au = JsonMap::new();
        let kind = a.kind.code();
        if kind != 0 {
            au.insert("areaUnitType".into(), enum_json(&AREA_UNIT_NAMES, kind));
        }
        if let Some(m) = &a.size {
            au.insert("firstUnitSize".into(), measure_json(m));
        }
        if let Some(m) = &a.second_size {
            au.insert("secondUnitSize".into(), measure_json(m));
        }
        gt.insert("areaUnit".into(), Json::Object(au));
    }
    for (k, m) in [("magnitude", &g.magnitude), ("maxupper", &g.max_upper)] {
        if let Some(m) = m {
            gt.insert(k.into(), measure_json(m));
        }
    }
    if let Some(z) = g.zone_form {
        let code = ToleranceZoneForm::ALL
            .iter()
            .position(|f| *f == z)
            .unwrap_or(0);
        gt.insert(
            "toleranceZoneForm".into(),
            enum_json(&ZONE_FORM_NAMES, i32::try_from(code).unwrap_or(0)),
        );
    }
    if !g.toleranced_id.is_empty() {
        gt.insert("toleranceId".into(), id_ref(&g.toleranced_id));
    }
    if let Some(m) = &g.displacement {
        gt.insert("displacement".into(), measure_json(m));
    }
    let gt = Json::Object(gt);
    let mut kind = JsonMap::new();
    kind.insert(
        "@type".into(),
        json!(type_url(&g.characteristic.message_name())),
    );
    if g.characteristic.takes_datums() {
        let refs: Vec<Json> = g
            .datum_references
            .iter()
            .map(|d| {
                json!({
                    "@type": type_url("PBDatumReferenceSingle"),
                    "referenceDatumId": id_ref(d),
                })
            })
            .collect();
        let mut wdr = JsonMap::new();
        wdr.insert("geometricTolerance".into(), gt);
        if !refs.is_empty() {
            wdr.insert("references".into(), Json::Array(refs));
        }
        kind.insert(
            "geometricToleranceWithDatumReference".into(),
            Json::Object(wdr),
        );
    } else {
        kind.insert("geometricTolerance".into(), gt);
    }
    match &g.projected {
        Some(p) if g.characteristic.has_projected_variant() => {
            let mut inner = kind;
            inner.remove("@type");
            let mut zone = JsonMap::new();
            if !p.origin_id.is_empty() {
                zone.insert("projectionOriginId".into(), id_ref(&p.origin_id));
            }
            if let Some(l) = &p.length {
                zone.insert("projectedLength".into(), measure_json(l));
            }
            json!({
                "@type": type_url(&format!(
                    "{}WithProjectedToleranceZone",
                    g.characteristic.message_name()
                )),
                "tolerance": Json::Object(inner),
                "projectedToleranceZone": Json::Object(zone),
            })
        }
        _ => Json::Object(kind),
    }
}

fn read_tolerance(v: &Json, key: &str) -> Option<PmiObject> {
    let msg = any_message(v)?;
    let (plain, projected) = match msg.strip_suffix("WithProjectedToleranceZone") {
        Some(p) => (p, true),
        None => (msg, false),
    };
    let characteristic = ToleranceCharacteristic::ALL
        .into_iter()
        .find(|c| c.message_name() == plain)?;
    let body = if projected { v.get("tolerance")? } else { v };
    let (gt, refs) = if characteristic.takes_datums() {
        let w = body.get("geometricToleranceWithDatumReference");
        (
            w.and_then(|x| x.get("geometricTolerance")),
            w.and_then(|x| x.get("references"))
                .and_then(Json::as_array)
                .map(|a| {
                    a.iter()
                        .filter(|r| any_message(r) == Some("PBDatumReferenceSingle"))
                        .map(|r| read_id(r.get("referenceDatumId")))
                        .collect()
                })
                .unwrap_or_default(),
        )
    } else {
        (body.get("geometricTolerance"), Vec::new())
    };
    let base = read_base(gt.and_then(|g| g.get("pmiBase")), key);
    let get = |k: &str| read_measure(gt.and_then(|g| g.get(k)));
    let area_unit = gt.and_then(|g| g.get("areaUnit")).map(|a| AreaUnit {
        kind: AreaUnitKind::from_code(
            read_enum(&AREA_UNIT_NAMES, a.get("areaUnitType")).unwrap_or(0),
        ),
        size: read_measure(a.get("firstUnitSize")),
        second_size: read_measure(a.get("secondUnitSize")),
    });
    // The unknown form (and any code past it) has no ISO literal and reads as no form.
    let zone_form = read_enum(
        &ZONE_FORM_NAMES,
        gt.and_then(|g| g.get("toleranceZoneForm")),
    )
    .and_then(|c| usize::try_from(c).ok())
    .and_then(|c| ToleranceZoneForm::ALL.get(c).copied());
    let projected = projected.then(|| {
        let z = v.get("projectedToleranceZone");
        ProjectedToleranceZone {
            length: read_measure(z.and_then(|x| x.get("projectedLength"))),
            origin_id: read_id(z.and_then(|x| x.get("projectionOriginId"))),
        }
    });
    let mut object = base.object;
    object.kind = PmiObjectKind::GeometricTolerance(GeometricTolerance {
        characteristic,
        magnitude: get("magnitude"),
        max_upper: get("maxupper"),
        displacement: get("displacement"),
        length_unit: get("lengthUnit"),
        area_unit,
        zone_form,
        projected,
        toleranced_id: read_id(gt.and_then(|g| g.get("toleranceId"))),
        datum_references: refs,
    });
    Some(object)
}

/// The `Any` of one object.
fn object_json(o: &PmiObject) -> Json {
    // The printer writes the type URL before the message's fields.
    let any = |m: &str, body: JsonMap<String, Json>| {
        let mut out = JsonMap::new();
        out.insert("@type".into(), json!(type_url(m)));
        out.extend(body);
        Json::Object(out)
    };
    let mut b = JsonMap::new();
    match &o.kind {
        PmiObjectKind::ShapeAspect {
            items,
            whole_component,
        } => {
            b.insert(
                "pmiBase".into(),
                base_json(o, None, &[(WHOLE_COMPONENT_ATTRIBUTE, *whole_component)]),
            );
            let paths: Vec<Json> = items.iter().map(SubEntityRef::to_json).collect();
            if !paths.is_empty() {
                b.insert("items".into(), Json::Array(paths));
            }
            any("PBShapeAspect", b)
        }
        PmiObjectKind::Datum { label, feature_id } => {
            b.insert(
                "shapeAspect".into(),
                json!({ "pmiBase": base_json(o, None, &[]) }),
            );
            if !feature_id.is_empty() {
                b.insert("targetDatumFeatureId".into(), id_ref(feature_id));
            }
            if !label.is_empty() {
                b.insert("datumId".into(), json!(label));
            }
            any("PBDatum", b)
        }
        PmiObjectKind::DatumFeature { target_id } => {
            let mut c = JsonMap::new();
            c.insert(
                "shapeAspect".into(),
                json!({ "pmiBase": base_json(o, None, &[]) }),
            );
            if !target_id.is_empty() {
                c.insert("componentIds".into(), json!({ "ids": [id_ref(target_id)] }));
            }
            b.insert("compositeShapeAspect".into(), Json::Object(c));
            any("PBDatumFeature", b)
        }
        PmiObjectKind::DimensionalSize {
            subtype,
            target_id,
            value,
        } => {
            b.insert("pmiBase".into(), base_json(o, None, &[]));
            b.insert("value".into(), mwt_json(value));
            if !target_id.is_empty() {
                b.insert("targetId".into(), id_ref(target_id));
            }
            if let Some(s) = subtype {
                b.insert(
                    "dimensionalSizeSubtype".into(),
                    enum_json(&SIZE_SUBTYPE_NAMES, *s),
                );
            }
            any("PBDimensionalSize", b)
        }
        PmiObjectKind::DimensionalLocation {
            subtype,
            relating_id,
            related_id,
            value,
            in_hole_pattern,
        } => {
            b.insert(
                "pmiBase".into(),
                base_json(o, None, &[(HOLE_PATTERN_ATTRIBUTE, *in_hole_pattern)]),
            );
            b.insert("value".into(), mwt_json(value));
            if !relating_id.is_empty() {
                b.insert("relatingTargetId".into(), id_ref(relating_id));
            }
            if !related_id.is_empty() {
                b.insert("relatedTargetId".into(), id_ref(related_id));
            }
            if let Some(s) = subtype {
                b.insert(
                    "linearDistanceSubtype".into(),
                    enum_json(&LOCATION_SUBTYPE_NAMES, *s),
                );
            }
            any("PBDimensionalLocation", b)
        }
        PmiObjectKind::GeometricTolerance(g) => tolerance_json(o, g),
        PmiObjectKind::SurfaceTexture {
            roughness,
            target_id,
        } => {
            b.insert("pmiBase".into(), base_json(o, None, &[]));
            if let Some(r) = roughness {
                b.insert("meanRoughness".into(), num(r.nominal));
            }
            if !target_id.is_empty() {
                b.insert("targetId".into(), id_ref(target_id));
            }
            any("PBSurfaceTexture", b)
        }
        PmiObjectKind::GeneralNote { items } => {
            b.insert("pmiBase".into(), base_json(o, None, &[]));
            let subs: Vec<Json> = items.iter().map(|i| id_ref(i)).collect();
            if !subs.is_empty() {
                b.insert("items".into(), Json::Array(subs));
            }
            any("PBGeneralNote", b)
        }
        PmiObjectKind::SimpleNote {
            text,
            target_id,
            anchor,
        } => {
            b.insert("pmiBase".into(), base_json(o, Some(*anchor), &[]));
            if !text.is_empty() {
                b.insert("value".into(), json!(text));
            }
            if !target_id.is_empty() {
                b.insert("noteTargetId".into(), json!(target_id));
            }
            any("PBSimpleNote", b)
        }
    }
}

/// Reads one map entry for the id set it was listed in; `None` for a type the set does
/// not accept.
fn read_object(set: usize, key: &str, v: &Json) -> Option<PmiObject> {
    let msg = any_message(v)?;
    let base_of = |k: &str| read_base(v.get(k), key);
    let with = |b: Base, kind: PmiObjectKind| {
        let mut o = b.object;
        o.kind = kind;
        o
    };
    match (set, msg) {
        (0, "PBShapeAspect") => {
            let b = base_of("pmiBase");
            let items = v
                .get("items")
                .and_then(Json::as_array)
                .map(|a| a.iter().map(SubEntityRef::from_json).collect())
                .unwrap_or_default();
            let whole = b.flags.iter().any(|f| f == WHOLE_COMPONENT_ATTRIBUTE);
            Some(with(
                b,
                PmiObjectKind::ShapeAspect {
                    items,
                    whole_component: whole,
                },
            ))
        }
        (0, "PBDatum") => {
            let b = read_base(v.pointer("/shapeAspect/pmiBase"), key);
            Some(with(
                b,
                PmiObjectKind::Datum {
                    label: v
                        .get("datumId")
                        .and_then(Json::as_str)
                        .unwrap_or_default()
                        .to_string(),
                    feature_id: read_id(v.get("targetDatumFeatureId")),
                },
            ))
        }
        (0, "PBDatumFeature") => {
            let b = read_base(v.pointer("/compositeShapeAspect/shapeAspect/pmiBase"), key);
            let target_id = read_id(v.pointer("/compositeShapeAspect/componentIds/ids/0"));
            Some(with(b, PmiObjectKind::DatumFeature { target_id }))
        }
        (1, "PBDimensionalSize") => Some(with(
            base_of("pmiBase"),
            PmiObjectKind::DimensionalSize {
                subtype: read_enum(&SIZE_SUBTYPE_NAMES, v.get("dimensionalSizeSubtype")),
                target_id: read_id(v.get("targetId")),
                value: read_mwt(v.get("value")),
            },
        )),
        (2, "PBDimensionalLocation") => {
            let b = base_of("pmiBase");
            let hole = b.flags.iter().any(|f| f == HOLE_PATTERN_ATTRIBUTE);
            Some(with(
                b,
                PmiObjectKind::DimensionalLocation {
                    subtype: read_enum(&LOCATION_SUBTYPE_NAMES, v.get("linearDistanceSubtype")),
                    relating_id: read_id(v.get("relatingTargetId")),
                    related_id: read_id(v.get("relatedTargetId")),
                    value: read_mwt(v.get("value")),
                    in_hole_pattern: hole,
                },
            ))
        }
        (3, _) => read_tolerance(v, key),
        (4, "PBSimpleNote") => {
            let b = base_of("pmiBase");
            let anchor = b.anchor;
            let s = |k: &str| {
                v.get(k)
                    .and_then(Json::as_str)
                    .unwrap_or_default()
                    .to_string()
            };
            Some(with(
                b,
                PmiObjectKind::SimpleNote {
                    text: s("value"),
                    target_id: s("noteTargetId"),
                    anchor,
                },
            ))
        }
        (5, "PBGeneralNote") => {
            let items = v
                .get("items")
                .and_then(Json::as_array)
                .map(|a| a.iter().map(|i| read_id(Some(i))).collect())
                .unwrap_or_default();
            Some(with(
                base_of("pmiBase"),
                PmiObjectKind::GeneralNote { items },
            ))
        }
        (6, "PBSurfaceTexture") => Some(with(
            base_of("pmiBase"),
            PmiObjectKind::SurfaceTexture {
                roughness: v
                    .get("meanRoughness")
                    .and_then(Json::as_f64)
                    .map(|r| Measure {
                        nominal: r,
                        unit: None,
                    }),
                target_id: read_id(v.get("targetId")),
            },
        )),
        _ => None,
    }
}

/// True for a message of the semantic schema that can sit in an `Any`.
fn is_known_message(m: &str) -> bool {
    const OTHERS: [&str; 31] = [
        "PBShapeAspect",
        "PBAllAroundShapeAspect",
        "PBBetweenShapeAspect",
        "PBComponentPathShapeAspect",
        "PBCompositeGroupShapeAspect",
        "PBCompositeShapeAspect",
        "PBDerivedShapeAspect",
        "PBSymmetricShapeAspect",
        "PBApex",
        "PBCentreOfSymmetry",
        "PBGeometricAlignment",
        "PBGeometricContact",
        "PBParallelOffset",
        "PBPerpendicularTo",
        "PBTangent",
        "PBSpatialExtension",
        "PBDatum",
        "PBDatumFeature",
        "PBDatumTarget",
        "PBDimensionalSize",
        "PBDimensionalSizeWithPath",
        "PBAngularSize",
        "PBDimensionalLocation",
        "PBDimensionalLocationWithPath",
        "PBDirectedDimensionalLocation",
        "PBAngularLocation",
        "PBSimpleNote",
        "PBGeneralNote",
        "PBSurfaceTexture",
        "PBDatumReferenceSingle",
        "PBDatumReferenceMultiple",
    ];
    OTHERS.contains(&m)
        || ToleranceCharacteristic::ALL.iter().any(|c| {
            let n = c.message_name();
            m == n || m.strip_suffix("WithProjectedToleranceZone") == Some(n.as_str())
        })
}

/// The id-set fields in set order (shape aspects, sizes, locations, tolerances, simple
/// notes, general notes, surface textures).
const ID_SETS: [&str; 7] = [
    "shapeAspectIdSet",
    "dimensionalSizeIdSet",
    "dimensionalLocationIdSet",
    "geometricToleranceIdSet",
    "simpleNoteIdSet",
    "generalNoteIdSet",
    "surfaceTextureIdSet",
];

/// The marker of the older text-archive form of the payload.
const LEGACY_ARCHIVE_MARKER: &str = "serialization::archive";

impl ExtensionData for SemanticExtensionData {
    const TYPE_ID: &'static str = "27B0057A-06C7-403d-B4EF-B46472F6EF0C";

    /// The protobuf JSON form of `PBSemanticExtensionData`, as the default printer writes
    /// it: `objectMap` from id to an `Any` of the object's message (type URLs under
    /// `type.googleapis.com/`), then the seven id sets, each `{"ids": [{"id": ...}]}`.
    /// Fields come in field-number order under their lowerCamelCase JSON names,
    /// enumerations as value names, whole doubles without a fraction, and fields at their
    /// default left out (proto3 optional fields are written whenever set).
    fn to_bytes(&self) -> Vec<u8> {
        let mut map = JsonMap::new();
        for (k, o) in &self.objects {
            map.insert(k.clone(), object_json(o));
        }
        let mut root = JsonMap::new();
        if !map.is_empty() {
            root.insert("objectMap".into(), Json::Object(map));
        }
        let sets = [
            self.shape_aspect_ids(),
            self.dimensional_size_ids(),
            self.dimensional_location_ids(),
            self.geometric_tolerance_ids(),
            self.simple_note_ids(),
            self.general_note_ids(),
            self.surface_texture_ids(),
        ];
        for (name, ids) in ID_SETS.iter().zip(sets) {
            if !ids.is_empty() {
                let ids: Vec<Json> = ids.iter().map(|i| id_ref(i)).collect();
                root.insert((*name).into(), json!({ "ids": ids }));
            }
        }
        Json::Object(root).to_string().into_bytes()
    }

    /// Walks the id sets and looks every id up in the map, taking only the types the
    /// set accepts; map entries no set lists are ignored. An `Any` whose type is not one
    /// of the semantic messages makes the whole payload load as empty.
    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let text = std::str::from_utf8(bytes)
            .map_err(|_| TranslatorError::parse("semantic PMI payload is not UTF-8"))?;
        if text.len() >= 30 && text[..text.len().min(64)].contains(LEGACY_ARCHIVE_MARKER) {
            return Err(TranslatorError::unsupported(
                "semantic PMI in the older text-archive form",
            ));
        }
        let root: Json = serde_json::from_str(text)
            .map_err(|e| TranslatorError::parse(format!("semantic PMI payload: {e}")))?;
        let mut out = Self::default();
        let map = root.get("objectMap").and_then(Json::as_object);
        if map.is_some_and(|m| {
            m.values()
                .any(|v| !any_message(v).is_some_and(is_known_message))
        }) {
            return Ok(out);
        }
        for (set, name) in ID_SETS.iter().enumerate() {
            let ids = root
                .get(*name)
                .and_then(|s| s.get("ids"))
                .and_then(Json::as_array);
            for id in ids.into_iter().flatten() {
                let key = read_id(Some(id));
                if let Some(o) = map
                    .and_then(|m| m.get(&key))
                    .and_then(|v| read_object(set, &key, v))
                {
                    out.objects.insert(key, o);
                }
            }
        }
        Ok(out)
    }

    fn transform_by(&mut self, m: &Matrix4) {
        for o in self.objects.values_mut() {
            if let PmiObjectKind::SimpleNote { anchor, .. } = &mut o.kind {
                *anchor = m.transform_point(*anchor);
            }
        }
    }
}

/// A STEP writer validation failure: the PMI id and what is wrong.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PmiIssue {
    /// The PMI object id.
    pub id: String,
    /// What failed.
    pub problem: PmiProblem,
}

/// The writer's validation rules.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PmiProblem {
    /// A tolerance measure (magnitude, max upper, length unit, displacement, area-unit
    /// size, projected length) does not carry a length unit.
    NotALengthUnit(&'static str),
    /// A rectangular area unit lacks one of its two lengths.
    RectangularAreaNeedsTwoLengths,
    /// A projected tolerance zone lacks the zone form or the projected length.
    ProjectedZoneIncomplete,
    /// A dimensional location in a hole-feature pattern targets a datum feature.
    HolePatternLocationOnDatumFeature,
}

/// Validates every object as the STEP writer does; failing objects are skipped by the
/// writer, which reports one event per issue.
#[must_use]
pub fn validate_for_step(data: &SemanticExtensionData) -> Vec<PmiIssue> {
    let mut out = Vec::new();
    let is_datum_feature = |id: &str| {
        matches!(
            data.query_object(id).map(|o| &o.kind),
            Some(PmiObjectKind::DatumFeature { .. })
        )
    };
    for o in data.objects() {
        let mut push = |p| {
            out.push(PmiIssue {
                id: o.id.clone(),
                problem: p,
            });
        };
        match &o.kind {
            PmiObjectKind::GeometricTolerance(g) => {
                for (name, m) in [
                    ("Magnitude", g.magnitude),
                    ("MaxUpper", g.max_upper),
                    ("LengthUnit", g.length_unit),
                    ("Displacement", g.displacement),
                ] {
                    if m.is_some_and(|m| !m.is_length()) {
                        push(PmiProblem::NotALengthUnit(name));
                    }
                }
                if let Some(a) = g.area_unit {
                    for m in [a.size, a.second_size].into_iter().flatten() {
                        if !m.is_length() {
                            push(PmiProblem::NotALengthUnit("AreaUnit"));
                        }
                    }
                    if a.kind == AreaUnitKind::Rectangular
                        && (a.size.is_none() || a.second_size.is_none())
                    {
                        push(PmiProblem::RectangularAreaNeedsTwoLengths);
                    }
                }
                if let Some(p) = &g.projected {
                    if g.zone_form.is_none() || p.length.is_none() {
                        push(PmiProblem::ProjectedZoneIncomplete);
                    }
                    if p.length.is_some_and(|l| !l.is_length()) {
                        push(PmiProblem::NotALengthUnit("ProjectedLength"));
                    }
                }
            }
            PmiObjectKind::DimensionalLocation {
                relating_id,
                related_id,
                in_hole_pattern: true,
                ..
            } if is_datum_feature(relating_id) || is_datum_feature(related_id) => {
                push(PmiProblem::HolePatternLocationOnDatumFeature);
            }
            _ => {}
        }
    }
    out
}

/// Keeps one active view per component: the first view marked active, in processing
/// order, stays active and every later active view is written inactive. Returns the
/// indices of the views that were demoted; the writer logs one exception event for each.
pub fn normalize_active_views(active: &mut [bool]) -> Vec<usize> {
    let mut seen = false;
    let mut demoted = Vec::new();
    for (i, a) in active.iter_mut().enumerate() {
        if *a {
            if seen {
                *a = false;
                demoted.push(i);
            }
            seen = true;
        }
    }
    demoted
}

/// Parses a PMI id set from a list of strings, rejecting duplicates.
///
/// # Errors
/// A duplicate id.
pub fn id_set(ids: &[&str]) -> Result<Vec<String>> {
    let mut out: Vec<String> = Vec::new();
    for id in ids {
        if out.iter().any(|x| x == id) {
            return Err(TranslatorError::invalid(format!("duplicate PMI id '{id}'")));
        }
        out.push((*id).to_string());
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn obj(id: &str, kind: PmiObjectKind) -> PmiObject {
        PmiObject {
            id: id.into(),
            name: String::new(),
            description: String::new(),
            attributes: Vec::new(),
            kind,
        }
    }

    fn tol(characteristic: ToleranceCharacteristic) -> GeometricTolerance {
        GeometricTolerance {
            characteristic,
            magnitude: Some(Measure::length(0.1, AtfUnit::Millimeter)),
            max_upper: None,
            displacement: None,
            length_unit: None,
            area_unit: None,
            zone_form: None,
            projected: None,
            toleranced_id: "sa1".into(),
            datum_references: Vec::new(),
        }
    }

    #[test]
    fn registry_ids_and_json_payload() {
        let mut s = SemanticExtensionData::default();
        let mut sa = obj(
            "sa1",
            PmiObjectKind::ShapeAspect {
                items: vec![SubEntityRef {
                    path: vec!["body1".into()],
                    sub_entity_id: "f1".into(),
                }],
                whole_component: true,
            },
        );
        sa.attributes.push(("k".into(), "v".into()));
        s.add_object(sa);
        s.add_object(obj(
            "df",
            PmiObjectKind::DatumFeature {
                target_id: "sa1".into(),
            },
        ));
        s.add_object(obj(
            "d",
            PmiObjectKind::Datum {
                label: "A".into(),
                feature_id: "df".into(),
            },
        ));
        let mut flat = tol(ToleranceCharacteristic::Flatness);
        flat.zone_form = Some(ToleranceZoneForm::Spherical);
        s.add_object(obj("gt1", PmiObjectKind::GeometricTolerance(flat)));
        let mut pos = tol(ToleranceCharacteristic::Position);
        pos.datum_references = vec!["d".into()];
        pos.projected = Some(ProjectedToleranceZone {
            length: Some(Measure::length(5.0, AtfUnit::Millimeter)),
            origin_id: "sa1".into(),
        });
        pos.area_unit = Some(AreaUnit {
            kind: AreaUnitKind::Rectangular,
            size: Some(Measure::length(1.0, AtfUnit::Millimeter)),
            second_size: Some(Measure::length(2.0, AtfUnit::Millimeter)),
        });
        s.add_object(obj("gt2", PmiObjectKind::GeometricTolerance(pos)));
        s.add_object(obj(
            "ds",
            PmiObjectKind::DimensionalSize {
                subtype: Some(3),
                target_id: "sa1".into(),
                value: MeasureWithTolerance {
                    value: Measure::length(10.0, AtfUnit::Millimeter),
                    tolerance: Some(PlusMinusTolerance {
                        lower: -0.1,
                        upper: 0.2,
                    }),
                },
            },
        ));
        s.add_object(obj(
            "dl",
            PmiObjectKind::DimensionalLocation {
                subtype: None,
                relating_id: "sa1".into(),
                related_id: "df".into(),
                value: MeasureWithTolerance {
                    value: Measure::length(4.0, AtfUnit::Inch),
                    tolerance: None,
                },
                in_hole_pattern: true,
            },
        ));
        s.add_object(obj(
            "sn",
            PmiObjectKind::SimpleNote {
                text: "note".into(),
                target_id: "sa1".into(),
                anchor: Point3::new(1.0, 2.0, 3.0),
            },
        ));
        s.add_object(obj(
            "gn",
            PmiObjectKind::GeneralNote {
                items: vec!["i1".into()],
            },
        ));
        s.add_object(obj(
            "st",
            PmiObjectKind::SurfaceTexture {
                roughness: Some(Measure {
                    nominal: 1.6,
                    unit: None,
                }),
                target_id: "sa1".into(),
            },
        ));
        assert_eq!(s.shape_aspect_ids(), vec!["d", "df", "sa1"]);
        assert_eq!(s.geometric_tolerance_ids(), vec!["gt1", "gt2"]);
        let bytes = s.to_bytes();
        let j: Json = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(
            j.pointer("/objectMap/gt1/@type").unwrap(),
            "type.googleapis.com/ATF.PMI3DAExtensionData.PBFlatnessTolerance"
        );
        assert_eq!(
            j.pointer("/objectMap/gt2/@type").unwrap(),
            "type.googleapis.com/ATF.PMI3DAExtensionData.PBPositionToleranceWithProjectedToleranceZone"
        );
        assert_eq!(
            j.pointer("/objectMap/gt1/geometricTolerance/toleranceZoneForm")
                .unwrap(),
            "kToleranceZoneFormType_SphericalDiameter"
        );
        assert_eq!(j.pointer("/objectMap/sn/noteTargetId").unwrap(), "sa1");
        assert_eq!(
            j.pointer("/objectMap/sa1/pmiBase/attributes/k/aStringValue")
                .unwrap(),
            "v"
        );
        assert_eq!(j.pointer("/shapeAspectIdSet/ids/0/id").unwrap(), "d");
        // Units and subtypes print as value names, whole doubles without a fraction.
        assert_eq!(
            j.pointer("/objectMap/ds/value/value/unit").unwrap(),
            "MILLIMETER"
        );
        assert_eq!(
            j.pointer("/objectMap/dl/value/value").unwrap(),
            &json!({ "nominalValue": 4, "unit": "INCH" })
        );
        // A note's anchor is the translation column of its placement, row by row.
        assert_eq!(
            j.pointer("/objectMap/sn/pmiBase/pmiPlaceholder/placement/element")
                .unwrap(),
            &json!([1, 0, 0, 1, 0, 1, 0, 2, 0, 0, 1, 3, 0, 0, 0, 1])
        );
        assert_eq!(j.pointer("/objectMap/st/meanRoughness").unwrap(), 1.6);
        assert_eq!(
            j.pointer("/objectMap/sa1/@type").unwrap(),
            "type.googleapis.com/ATF.PMI3DAExtensionData.PBShapeAspect"
        );
        // Field-number order: the type URL first, then the base, then the rest.
        let keys: Vec<&String> = j
            .pointer("/objectMap/ds")
            .unwrap()
            .as_object()
            .unwrap()
            .keys()
            .collect();
        assert_eq!(keys[..3], ["@type", "pmiBase", "value"]);
        // The parser takes enumeration numbers as well as names.
        let numbered = String::from_utf8(bytes.clone())
            .unwrap()
            .replace("\"kToleranceZoneFormType_SphericalDiameter\"", "1");
        assert_eq!(
            SemanticExtensionData::from_bytes(numbered.as_bytes()).unwrap(),
            s
        );
        let back = SemanticExtensionData::from_bytes(&bytes).unwrap();
        assert_eq!(back, s);
        // Another host is accepted; an unknown message type empties the whole payload.
        let other = String::from_utf8(bytes.clone())
            .unwrap()
            .replace("type.googleapis.com/", "type.googleprod.com/");
        assert_eq!(
            SemanticExtensionData::from_bytes(other.as_bytes()).unwrap(),
            s
        );
        let unknown = String::from_utf8(bytes)
            .unwrap()
            .replace("PBGeneralNote", "PBNoSuchThing");
        assert_eq!(
            SemanticExtensionData::from_bytes(unknown.as_bytes()).unwrap(),
            SemanticExtensionData::default()
        );
        // Entries no id set lists are ignored.
        let lone = r#"{"objectMap":{"x":{"@type":"type.googleapis.com/ATF.PMI3DAExtensionData.PBGeneralNote"}}}"#;
        assert!(
            SemanticExtensionData::from_bytes(lone.as_bytes())
                .unwrap()
                .objects()
                .next()
                .is_none()
        );
        let legacy = b"22 serialization::archive 19 0 0 1 2 3";
        assert!(SemanticExtensionData::from_bytes(legacy).is_err());
        assert!(id_set(&["a", "a"]).is_err());
        assert_eq!(
            ToleranceCharacteristic::TotalRunout.message_name(),
            "PBTotalRunoutTolerance"
        );
    }

    #[test]
    fn step_validation_rules() {
        let mut s = SemanticExtensionData::default();
        let mut bad = tol(ToleranceCharacteristic::Position);
        bad.magnitude = Some(Measure {
            nominal: 1.0,
            unit: Some(AtfUnit::Degree),
        });
        bad.area_unit = Some(AreaUnit {
            kind: AreaUnitKind::Rectangular,
            size: Some(Measure::length(1.0, AtfUnit::Millimeter)),
            second_size: None,
        });
        bad.projected = Some(ProjectedToleranceZone {
            length: Some(Measure::length(5.0, AtfUnit::Millimeter)),
            origin_id: String::new(),
        });
        s.add_object(obj("gt", PmiObjectKind::GeometricTolerance(bad)));
        s.add_object(obj(
            "df",
            PmiObjectKind::DatumFeature {
                target_id: "sa".into(),
            },
        ));
        let value = MeasureWithTolerance {
            value: Measure::length(10.0, AtfUnit::Millimeter),
            tolerance: None,
        };
        s.add_object(obj(
            "dl",
            PmiObjectKind::DimensionalLocation {
                subtype: Some(1),
                relating_id: "df".into(),
                related_id: "x".into(),
                value,
                in_hole_pattern: true,
            },
        ));
        let issues = validate_for_step(&s);
        let problems: Vec<PmiProblem> = issues.iter().map(|i| i.problem).collect();
        assert_eq!(
            problems,
            vec![
                PmiProblem::HolePatternLocationOnDatumFeature,
                PmiProblem::NotALengthUnit("Magnitude"),
                PmiProblem::RectangularAreaNeedsTwoLengths,
                PmiProblem::ProjectedZoneIncomplete,
            ]
        );
    }

    #[test]
    fn views_names_and_literals() {
        let mut v = [false, true, true, true];
        assert_eq!(normalize_active_views(&mut v), vec![2, 3]);
        assert_eq!(v, [false, true, false, false]);
        assert!(normalize_active_views(&mut v).is_empty());
        assert_eq!(
            ToleranceCharacteristic::ALL
                .iter()
                .filter(|c| c.has_projected_variant())
                .count(),
            4
        );
        assert_eq!(ToleranceZoneForm::NonUniform.literal(), "non uniform");
    }
}
