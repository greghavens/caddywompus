//! `atf_pmi3da_extension_data` (§5.3): semantic PMI (a registry of PMI objects keyed by
//! id), the STEP writer's validation rules and its generated entity names.

use std::collections::BTreeMap;

use cw_math::{Matrix4, Point3};

use super::proto::{Reader, Writer};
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

/// The semantic PMI object kinds (the subset carried locally).
#[derive(Clone, Debug, PartialEq)]
pub enum PmiObjectKind {
    /// `ShapeAspect`: B-Rep sub-entity references.
    ShapeAspect {
        /// The referenced items (`PathWithSubEntId` strings).
        items: Vec<String>,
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
        /// `DimensionalSizeSubtype`.
        subtype: String,
        /// `TargetId`.
        target_id: String,
        /// `Value`.
        value: MeasureWithTolerance,
    },
    /// `DimensionalLocation`.
    DimensionalLocation {
        /// `LinearDistanceSubtype`.
        subtype: String,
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

    /// `ShapeAspectIds`.
    #[must_use]
    pub fn shape_aspect_ids(&self) -> Vec<String> {
        self.ids(|k| matches!(k, PmiObjectKind::ShapeAspect { .. }))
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

impl ExtensionData for SemanticExtensionData {
    /// The `kExtensionDataTypeId` string is not recorded; this crate uses the class name
    /// (`UNCERTAIN.md`).
    const TYPE_ID: &'static str = "PMI3DAExtensionData::SemanticExtensionData";

    /// `PBSemanticExtensionData`: the object map at field 1 (key 1, value 2) and the id
    /// sets at fields 2–8 (shape aspects, sizes, locations, tolerances, simple notes,
    /// general notes, surface textures). The value message layout and the id-set element
    /// type are not recorded; this crate writes the value as its own message (1 id, 2
    /// name, 3 description, 4 repeated attribute pairs, 5 kind label) and the sets as
    /// repeated strings (`UNCERTAIN.md`).
    fn to_bytes(&self) -> Vec<u8> {
        let mut w = Writer::new();
        for (k, o) in &self.objects {
            let mut v = Writer::new();
            v.string(1, &o.id);
            v.string(2, &o.name);
            v.string(3, &o.description);
            for (a, b) in &o.attributes {
                let mut p = Writer::new();
                p.string(1, a);
                p.string(2, b);
                v.message(4, &p.finish());
            }
            v.string(5, o.kind.label());
            let mut e = Writer::new();
            e.string(1, k);
            e.message(2, &v.finish());
            w.message(1, &e.finish());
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
        for (i, set) in sets.iter().enumerate() {
            for id in set {
                w.bytes_always(2 + i as u32, id.as_bytes());
            }
        }
        w.finish()
    }

    /// Reads the keys with each object's id, name, description and attributes; the
    /// object content itself is not carried by this crate's value message, so objects
    /// come back as empty general notes (the kind label is kept as the attribute
    /// `pmiKind`).
    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(bytes).fields()? {
            if f != 1 {
                continue;
            }
            let mut key = String::new();
            let mut obj = PmiObject {
                id: String::new(),
                name: String::new(),
                description: String::new(),
                attributes: Vec::new(),
                kind: PmiObjectKind::GeneralNote { items: Vec::new() },
            };
            for (g, x) in Reader::new(v.as_bytes()?).fields()? {
                match g {
                    1 => key = x.as_str()?.to_string(),
                    2 => {
                        for (h, y) in Reader::new(x.as_bytes()?).fields()? {
                            match h {
                                1 => obj.id = y.as_str()?.to_string(),
                                2 => obj.name = y.as_str()?.to_string(),
                                3 => obj.description = y.as_str()?.to_string(),
                                4 => {
                                    let (mut a, mut b) = (String::new(), String::new());
                                    for (i, z) in Reader::new(y.as_bytes()?).fields()? {
                                        match i {
                                            1 => a = z.as_str()?.to_string(),
                                            2 => b = z.as_str()?.to_string(),
                                            _ => {}
                                        }
                                    }
                                    obj.attributes.push((a, b));
                                }
                                5 => obj
                                    .attributes
                                    .push(("pmiKind".into(), y.as_str()?.to_string())),
                                _ => {}
                            }
                        }
                    }
                    _ => {}
                }
            }
            if obj.id.is_empty() {
                obj.id.clone_from(&key);
            }
            out.objects.insert(key, obj);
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

/// Keeps one active view per component: when several are active, all but the first are
/// reset (which one survives is this crate's reading, `UNCERTAIN.md`). Returns true when
/// a reset happened (the writer logs a warning).
pub fn normalize_active_views(active: &mut [bool]) -> bool {
    let mut seen = false;
    let mut reset = false;
    for a in active.iter_mut() {
        if *a {
            if seen {
                *a = false;
                reset = true;
            }
            seen = true;
        }
    }
    reset
}

/// The STEP writer's generated names: `DatumSystem.%u`, `ShapeAspect.%u` and
/// `ShapeAspectRelationship.%u`, each from its own sequential counter. The first value
/// is not recorded; this crate starts at 1 (`UNCERTAIN.md`).
#[derive(Clone, Debug)]
pub struct StepPmiNamer {
    datum_system: u32,
    shape_aspect: u32,
    relationship: u32,
}

impl Default for StepPmiNamer {
    fn default() -> Self {
        Self {
            datum_system: 1,
            shape_aspect: 1,
            relationship: 1,
        }
    }
}

impl StepPmiNamer {
    /// The next `DatumSystem.%u`.
    pub fn datum_system(&mut self) -> String {
        let n = self.datum_system;
        self.datum_system += 1;
        format!("DatumSystem.{n}")
    }

    /// The next `ShapeAspect.%u`.
    pub fn shape_aspect(&mut self) -> String {
        let n = self.shape_aspect;
        self.shape_aspect += 1;
        format!("ShapeAspect.{n}")
    }

    /// The next `ShapeAspectRelationship.%u`.
    pub fn shape_aspect_relationship(&mut self) -> String {
        let n = self.relationship;
        self.relationship += 1;
        format!("ShapeAspectRelationship.{n}")
    }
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
    fn registry_ids_and_payload_keys() {
        let mut s = SemanticExtensionData::default();
        s.add_object(obj(
            "sa1",
            PmiObjectKind::ShapeAspect {
                items: vec!["f1".into()],
                whole_component: false,
            },
        ));
        s.add_object(obj(
            "gt1",
            PmiObjectKind::GeometricTolerance(tol(ToleranceCharacteristic::Flatness)),
        ));
        assert_eq!(s.shape_aspect_ids(), vec!["sa1"]);
        assert_eq!(s.geometric_tolerance_ids(), vec!["gt1"]);
        let back = SemanticExtensionData::from_bytes(&s.to_bytes()).unwrap();
        assert!(back.query_object("sa1").is_some());
        assert!(
            back.query_object("gt1")
                .unwrap()
                .attributes
                .contains(&("pmiKind".to_string(), "GeometricTolerance".to_string()))
        );
        assert!(id_set(&["a", "a"]).is_err());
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
                subtype: "linear distance".into(),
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
        assert!(normalize_active_views(&mut v));
        assert_eq!(v, [false, true, false, false]);
        assert!(!normalize_active_views(&mut v));
        let mut n = StepPmiNamer::default();
        assert_eq!(n.datum_system(), "DatumSystem.1");
        assert_eq!(n.datum_system(), "DatumSystem.2");
        assert_eq!(n.shape_aspect(), "ShapeAspect.1");
        assert_eq!(n.shape_aspect_relationship(), "ShapeAspectRelationship.1");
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
