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
    /// Square.
    Square,
    /// Circular.
    Circular,
    /// Rectangular (needs both sizes).
    Rectangular,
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

fn measure_json(m: &Measure) -> Json {
    let mut o = JsonMap::new();
    if m.nominal != 0.0 {
        o.insert("value".into(), json!(m.nominal));
    }
    let code = m.unit.map_or(0, AtfUnit::code);
    if code != 0 {
        o.insert("unit".into(), json!(code));
    }
    Json::Object(o)
}

fn read_measure(v: Option<&Json>) -> Option<Measure> {
    let v = v?;
    Some(Measure {
        nominal: v.get("value").and_then(Json::as_f64).unwrap_or(0.0),
        unit: v
            .get("unit")
            .and_then(Json::as_i64)
            .and_then(|c| AtfUnit::from_code(c as i32)),
    })
}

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
            "plusMinusTolerance".into(),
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
    let b = v.and_then(|x| x.pointer("/plusMinusTolerance/bounds"));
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

/// The base part (`PBPMIBase`): id, name, description, the placeholder of a note and
/// the attributes as string variants; `extra` adds boolean attributes.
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
            "placeholder".into(),
            json!({ "placement": { "origin": { "x": p.x, "y": p.y, "z": p.z } } }),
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
    let anchor = v
        .and_then(|x| x.pointer("/placeholder/placement/origin"))
        .map_or(Point3::new(0.0, 0.0, 0.0), |o| {
            let c = |k: &str| o.get(k).and_then(Json::as_f64).unwrap_or(0.0);
            Point3::new(c("x"), c("y"), c("z"))
        });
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

fn opt_i32(v: Option<&Json>, k: &str) -> Option<i32> {
    v.and_then(|x| x.get(k))
        .and_then(Json::as_i64)
        .map(|c| c as i32)
}

fn tolerance_json(o: &PmiObject, g: &GeometricTolerance) -> Json {
    let mut gt = JsonMap::new();
    gt.insert("base".into(), base_json(o, None, &[]));
    if let Some(m) = &g.length_unit {
        gt.insert("lengthUnit".into(), measure_json(m));
    }
    if let Some(a) = &g.area_unit {
        let mut au = JsonMap::new();
        let kind = match a.kind {
            AreaUnitKind::Square => 0,
            AreaUnitKind::Circular => 1,
            AreaUnitKind::Rectangular => 2,
        };
        if kind != 0 {
            au.insert("type".into(), json!(kind));
        }
        if let Some(m) = &a.size {
            au.insert("size".into(), measure_json(m));
        }
        if let Some(m) = &a.second_size {
            au.insert("secondSize".into(), measure_json(m));
        }
        gt.insert("areaUnit".into(), Json::Object(au));
    }
    for (k, m) in [
        ("magnitude", &g.magnitude),
        ("maxUpper", &g.max_upper),
        ("displacement", &g.displacement),
    ] {
        if let Some(m) = m {
            gt.insert(k.into(), measure_json(m));
        }
    }
    if let Some(z) = g.zone_form {
        let code = ToleranceZoneForm::ALL
            .iter()
            .position(|f| *f == z)
            .unwrap_or(0);
        gt.insert("toleranceZoneForm".into(), json!(code));
    }
    if !g.toleranced_id.is_empty() {
        gt.insert("tolerancedId".into(), id_ref(&g.toleranced_id));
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
                    "datum": id_ref(d),
                })
            })
            .collect();
        let mut wdr = JsonMap::new();
        wdr.insert("geometricTolerance".into(), gt);
        if !refs.is_empty() {
            wdr.insert("datumReferences".into(), Json::Array(refs));
        }
        kind.insert("withDatumReference".into(), Json::Object(wdr));
    } else {
        kind.insert("geometricTolerance".into(), gt);
    }
    match &g.projected {
        Some(p) if g.characteristic.has_projected_variant() => {
            let mut inner = kind;
            inner.remove("@type");
            let mut zone = JsonMap::new();
            if !p.origin_id.is_empty() {
                zone.insert("projectionOrigin".into(), id_ref(&p.origin_id));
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
        let w = body.get("withDatumReference");
        (
            w.and_then(|x| x.get("geometricTolerance")),
            w.and_then(|x| x.get("datumReferences"))
                .and_then(Json::as_array)
                .map(|a| {
                    a.iter()
                        .filter(|r| any_message(r) == Some("PBDatumReferenceSingle"))
                        .map(|r| read_id(r.get("datum")))
                        .collect()
                })
                .unwrap_or_default(),
        )
    } else {
        (body.get("geometricTolerance"), Vec::new())
    };
    let base = read_base(gt.and_then(|g| g.get("base")), key);
    let get = |k: &str| read_measure(gt.and_then(|g| g.get(k)));
    let area_unit = gt.and_then(|g| g.get("areaUnit")).map(|a| AreaUnit {
        kind: match a.get("type").and_then(Json::as_i64).unwrap_or(0) {
            0 => AreaUnitKind::Square,
            1 => AreaUnitKind::Circular,
            _ => AreaUnitKind::Rectangular,
        },
        size: read_measure(a.get("size")),
        second_size: read_measure(a.get("secondSize")),
    });
    let zone_form = opt_i32(gt, "toleranceZoneForm").map(|c| {
        ToleranceZoneForm::ALL
            .get(c as usize)
            .copied()
            .unwrap_or(ToleranceZoneForm::NonUniform)
    });
    let projected = projected.then(|| {
        let z = v.get("projectedToleranceZone");
        ProjectedToleranceZone {
            length: read_measure(z.and_then(|x| x.get("projectedLength"))),
            origin_id: read_id(z.and_then(|x| x.get("projectionOrigin"))),
        }
    });
    let mut object = base.object;
    object.kind = PmiObjectKind::GeometricTolerance(GeometricTolerance {
        characteristic,
        magnitude: get("magnitude"),
        max_upper: get("maxUpper"),
        displacement: get("displacement"),
        length_unit: get("lengthUnit"),
        area_unit,
        zone_form,
        projected,
        toleranced_id: read_id(gt.and_then(|g| g.get("tolerancedId"))),
        datum_references: refs,
    });
    Some(object)
}

/// The `Any` of one object.
fn object_json(o: &PmiObject) -> Json {
    let any = |m: &str, mut body: JsonMap<String, Json>| {
        body.insert("@type".into(), json!(type_url(m)));
        Json::Object(body)
    };
    let mut b = JsonMap::new();
    match &o.kind {
        PmiObjectKind::ShapeAspect {
            items,
            whole_component,
        } => {
            b.insert(
                "base".into(),
                base_json(o, None, &[(WHOLE_COMPONENT_ATTRIBUTE, *whole_component)]),
            );
            let paths: Vec<Json> = items.iter().map(SubEntityRef::to_json).collect();
            if !paths.is_empty() {
                b.insert("paths".into(), Json::Array(paths));
            }
            any("PBShapeAspect", b)
        }
        PmiObjectKind::Datum { label, feature_id } => {
            b.insert(
                "shapeAspect".into(),
                json!({ "base": base_json(o, None, &[]) }),
            );
            if !feature_id.is_empty() {
                b.insert("targetDatumFeature".into(), id_ref(feature_id));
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
                json!({ "base": base_json(o, None, &[]) }),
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
            b.insert("base".into(), base_json(o, None, &[]));
            b.insert("value".into(), mwt_json(value));
            if !target_id.is_empty() {
                b.insert("target".into(), id_ref(target_id));
            }
            if let Some(s) = subtype {
                b.insert("subtype".into(), json!(s));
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
                "base".into(),
                base_json(o, None, &[(HOLE_PATTERN_ATTRIBUTE, *in_hole_pattern)]),
            );
            b.insert("value".into(), mwt_json(value));
            if !relating_id.is_empty() {
                b.insert("relatingTarget".into(), id_ref(relating_id));
            }
            if !related_id.is_empty() {
                b.insert("relatedTarget".into(), id_ref(related_id));
            }
            if let Some(s) = subtype {
                b.insert("linearDistanceSubtype".into(), json!(s));
            }
            any("PBDimensionalLocation", b)
        }
        PmiObjectKind::GeometricTolerance(g) => tolerance_json(o, g),
        PmiObjectKind::SurfaceTexture {
            roughness,
            target_id,
        } => {
            b.insert("base".into(), base_json(o, None, &[]));
            if let Some(r) = roughness {
                b.insert("roughness".into(), json!(r.nominal));
            }
            if !target_id.is_empty() {
                b.insert("target".into(), id_ref(target_id));
            }
            any("PBSurfaceTexture", b)
        }
        PmiObjectKind::GeneralNote { items } => {
            b.insert("base".into(), base_json(o, None, &[]));
            let subs: Vec<Json> = items.iter().map(|i| id_ref(i)).collect();
            if !subs.is_empty() {
                b.insert("subItems".into(), Json::Array(subs));
            }
            any("PBGeneralNote", b)
        }
        PmiObjectKind::SimpleNote {
            text,
            target_id,
            anchor,
        } => {
            b.insert("base".into(), base_json(o, Some(*anchor), &[]));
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
            let b = base_of("base");
            let items = v
                .get("paths")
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
            let b = read_base(v.pointer("/shapeAspect/base"), key);
            Some(with(
                b,
                PmiObjectKind::Datum {
                    label: v
                        .get("datumId")
                        .and_then(Json::as_str)
                        .unwrap_or_default()
                        .to_string(),
                    feature_id: read_id(v.get("targetDatumFeature")),
                },
            ))
        }
        (0, "PBDatumFeature") => {
            let b = read_base(v.pointer("/compositeShapeAspect/shapeAspect/base"), key);
            let target_id = read_id(v.pointer("/compositeShapeAspect/componentIds/ids/0"));
            Some(with(b, PmiObjectKind::DatumFeature { target_id }))
        }
        (1, "PBDimensionalSize") => Some(with(
            base_of("base"),
            PmiObjectKind::DimensionalSize {
                subtype: opt_i32(Some(v), "subtype"),
                target_id: read_id(v.get("target")),
                value: read_mwt(v.get("value")),
            },
        )),
        (2, "PBDimensionalLocation") => {
            let b = base_of("base");
            let hole = b.flags.iter().any(|f| f == HOLE_PATTERN_ATTRIBUTE);
            Some(with(
                b,
                PmiObjectKind::DimensionalLocation {
                    subtype: opt_i32(Some(v), "linearDistanceSubtype"),
                    relating_id: read_id(v.get("relatingTarget")),
                    related_id: read_id(v.get("relatedTarget")),
                    value: read_mwt(v.get("value")),
                    in_hole_pattern: hole,
                },
            ))
        }
        (3, _) => read_tolerance(v, key),
        (4, "PBSimpleNote") => {
            let b = base_of("base");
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
                .get("subItems")
                .and_then(Json::as_array)
                .map(|a| a.iter().map(|i| read_id(Some(i))).collect())
                .unwrap_or_default();
            Some(with(base_of("base"), PmiObjectKind::GeneralNote { items }))
        }
        (6, "PBSurfaceTexture") => Some(with(
            base_of("base"),
            PmiObjectKind::SurfaceTexture {
                roughness: v.get("roughness").and_then(Json::as_f64).map(|r| Measure {
                    nominal: r,
                    unit: None,
                }),
                target_id: read_id(v.get("target")),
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

    /// The protobuf JSON form of `PBSemanticExtensionData`: `objectMap` from id to an
    /// `Any` of the object's message (type URLs under `type.googleapis.com/`), then the
    /// seven id sets. Enumerations are written as their numbers, defaults are left out.
    /// Field names are the schema's where it names them (the string fields and the map);
    /// the others follow the same lowerCamelCase convention under this crate's names.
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
            1
        );
        assert_eq!(j.pointer("/objectMap/sn/noteTargetId").unwrap(), "sa1");
        assert_eq!(
            j.pointer("/objectMap/sa1/base/attributes/k/aStringValue")
                .unwrap(),
            "v"
        );
        assert_eq!(j.pointer("/shapeAspectIdSet/ids/0/id").unwrap(), "d");
        // Millimetres are unit code 14 of the unit table.
        assert_eq!(j.pointer("/objectMap/ds/value/value/unit").unwrap(), 14);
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
