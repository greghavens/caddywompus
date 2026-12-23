//! The Scalaris data model (ext §4.1–§4.3 and Appendix B).
//!
//! Scalaris is the neutral, solver-independent simulation data model: a
//! folder of JSON documents (plus binary sidecar data) describing a
//! simulation project, its geometry references, materials, loads,
//! constraints, meshes, solver settings, solver outputs and results. The
//! settled reader behaviour: a folder without `project.json` is rejected
//! ("folder does not contain project.json"); a relationships document has a
//! `relationships` member whose `data` is an array of `{ "id", "type" }`
//! entries, and a missing member or a non-array is a syntax error; the
//! external file reader uses `attributes.extension` to form a
//! `.file.<extension>` suffix and also handles a bare `.file`; ids are
//! strings even when filenames have numeric stems.
//!
//! The library version is 14.160.6. A `Version` string splits at dots into
//! exactly three fields, each passing through signed base-10 conversion; a
//! field count other than three sets all components to −1, negative
//! components fail the format check (−9991), a decimal prefix suffices even
//! with trailing text, a field without digits raises `invalid_argument` and
//! signed 32-bit overflow raises `out_of_range`. The comparison checks major
//! first: a higher major fails (−9992), a lower one bypasses the
//! newer-version check, an equal major with a higher minor generates a
//! warning (2), and a higher patch alone does not issue that warning.
//!
//! An object whose type is unknown to this library version is a "future
//! object": it is skipped (`ReadingFutureObject`), carried forward for
//! re-saving when a known base class can be created (`FutureObjectLoaded`),
//! and skipped with a warning when no base class can be created. An object
//! whose JSON type does not match the expected object type is skipped with a
//! warning, not an error. A `BinarySerializer` can be loaded and saved
//! directly, not only through a project.
//!
//! Appendix B separates the default object names and field descriptors
//! recovered from the type methods: 241 default types with 771 named field
//! entries. Two native names end in one ASCII space (`Attributes ` and
//! `Magnitude `); the space before the equals sign is preserved. The kind
//! numbers after each equals sign are native kind numbers, never part of a
//! JSON key. Reader acceptance, requiredness and value encoding questions,
//! the exceptions the reader instantiates, inherited/omitted members, enum
//! spelling, external encodings and future-type preservation are open spec
//! question U-11.

/// The reader error and status kinds (§4.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReaderKind {
    /// `ReadingJson`.
    ReadingJson,
    /// `JsonSyntax`.
    JsonSyntax,
    /// `HigherVersion`: a higher major fails with −9992.
    HigherVersion,
    /// `BadVersionFormat`: negative components fail with −9991.
    BadVersionFormat,
    /// `ReadingFile`.
    ReadingFile,
    /// `ReadingObject`.
    ReadingObject,
    /// `ReadingFutureObject`: an unknown type is skipped.
    ReadingFutureObject,
    /// `FutureObjectLoaded`: the unknown data is carried forward.
    FutureObjectLoaded,
    /// `JsonValueOutOfRange`.
    JsonValueOutOfRange,
    /// `JsonValueNotConvertibleToReal`.
    JsonValueNotConvertibleToReal,
    /// `PathNotDirectory`.
    PathNotDirectory,
}

/// The project root document (§4.2); a folder without it is rejected.
pub const PROJECT_FILE: &str = "project.json";

/// The error meaning of a folder without the project root document (§4.2).
pub const MISSING_PROJECT_MESSAGE: &str = "folder does not contain project.json";

/// The entity mapping document (§4.2).
pub const MODEL_MAPPING_FILE: &str = "modelMapping.json";

/// The relationship document suffix (§4.2).
pub const RELATIONSHIPS_SUFFIX: &str = ".relationships.json";

/// The relationship document member (§4.2).
pub const RELATIONSHIPS_MEMBER: &str = "relationships";

/// The relationships member's data member (§4.2).
pub const RELATIONSHIPS_DATA_MEMBER: &str = "data";

/// Whether a folder holds the project root document (§4.2); a folder without
/// it is rejected.
#[must_use]
pub const fn folder_has_project(has_project_json: bool) -> bool {
    has_project_json
}

/// One object document name (§4.2): `<n>.json` for a numbered object.
#[must_use]
pub fn object_document_name(n: u32) -> String {
    format!("{n}.json")
}

/// One relationship document name (§4.2): `<name>.relationships.json`.
#[must_use]
pub fn relationships_document_name(name: &str) -> String {
    format!("{name}{RELATIONSHIPS_SUFFIX}")
}

/// Whether a relationships member is valid (§4.2): the member is present and
/// its `data` is an array of `{ "id", "type" }` entries. A missing member or
/// a non-array `data` is a syntax error.
#[must_use]
pub const fn relationships_member_ok(has_member: bool, data_is_array: bool) -> bool {
    has_member && data_is_array
}

/// The external file reader suffix (§4.2): `attributes.extension` forms a
/// `.file.<extension>` suffix; a bare `.file` is also handled.
#[must_use]
pub fn external_file_name(extension: Option<&str>) -> String {
    match extension {
        Some(ext) => format!(".file.{ext}"),
        None => ".file".to_owned(),
    }
}

/// The id rendering (§4.2): ids are strings even when filenames have numeric
/// stems, so a numeric stem is kept as the string id.
#[must_use]
pub fn id_from_stem(stem: &str) -> String {
    stem.to_owned()
}

/// The reference styles (§4.2).
pub const REFERENCE_STYLES: [&str; 3] = [
    "JsonWithCachedReferences",
    "JsonWithLightReferences",
    "JsonWithMixedReferences",
];

/// The binary serializer objects (§4.2).
pub const BINARY_SERIALIZERS: [&str; 2] = ["BinarySerializer", "ExternalSerializer"];

/// The mesh encodings (§4.2).
pub const MESH_ENCODINGS: [&str; 4] = [
    "MeshRunLengthEncoding",
    "MeshSparseEncoding",
    "MeshBlock",
    "MultiBlockMesh",
];

/// The separated writer member names (§4.2): an object is emitted under
/// `data`, with quoted `type` and `id`, then `attributes`; file-backed data
/// can add `datafileattributes`. The single-file writer can emit
/// `relationships` inline.
pub const SEPARATED_WRITER_MEMBERS: [&str; 5] =
    ["data", "type", "id", "attributes", "datafileattributes"];

/// The library version (§4.2).
pub const LIBRARY_VERSION: &str = "14.160.6";

/// The format-check failure code: negative components fail with it (§4.2).
pub const NEGATIVE_COMPONENT_CODE: i32 = -9991;

/// The higher-major failure code (§4.2).
pub const HIGHER_MAJOR_CODE: i32 = -9992;

/// The higher-minor warning code (§4.2).
pub const HIGHER_MINOR_WARNING: i32 = 2;

/// A version-component parse failure (§4.2): a field without digits raises
/// `invalid_argument`; signed 32-bit overflow raises `out_of_range`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VersionParseError {
    /// A field without digits (`invalid_argument`).
    InvalidArgument,
    /// Signed 32-bit overflow (`out_of_range`).
    OutOfRange,
}

/// One version field through signed base-10 conversion (§4.2): an optional
/// sign, then the decimal prefix (a prefix suffices even with trailing
/// text); a field without digits raises `invalid_argument` and signed 32-bit
/// overflow raises `out_of_range`.
fn parse_signed_base10(field: &str) -> Result<i64, VersionParseError> {
    let bytes = field.as_bytes();
    let mut i = 0;
    let mut negative = false;
    if i < bytes.len() && (bytes[i] == b'-' || bytes[i] == b'+') {
        negative = bytes[i] == b'-';
        i += 1;
    }
    let start = i;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        i += 1;
    }
    if i == start {
        return Err(VersionParseError::InvalidArgument);
    }
    let digits = &field[start..i];
    let mut value: i64 = 0;
    for b in digits.bytes() {
        value = value * 10 + i64::from(b - b'0');
        // Signed 32-bit overflow raises out_of_range at conversion.
        if value > i64::from(i32::MAX) {
            return Err(VersionParseError::OutOfRange);
        }
    }
    Ok(if negative { -value } else { value })
}

/// Split a `Version` at dots into exactly three fields and pass each through
/// signed base-10 conversion (§4.2). A field count other than three sets all
/// components to −1.
pub fn parse_version(version: &str) -> Result<[i64; 3], VersionParseError> {
    let parts: Vec<&str> = version.split('.').collect();
    if parts.len() != 3 {
        return Ok([-1, -1, -1]);
    }
    let mut out = [0i64; 3];
    for (i, part) in parts.iter().enumerate() {
        out[i] = parse_signed_base10(part)?;
    }
    Ok(out)
}

/// The format check (§4.2): negative components fail with −9991.
#[must_use]
pub fn version_format_ok(components: [i64; 3]) -> bool {
    components.iter().all(|&c| c >= 0)
}

/// The version-comparison outcome (§4.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VersionCheck {
    /// The newer-version check is accepted.
    Ok,
    /// A higher major fails with −9992.
    MajorFailure,
    /// A lower major bypasses the newer-version check.
    Bypassed,
    /// An equal major with a higher minor generates the warning (2).
    MinorWarning,
}

/// Compare versions (§4.2): major first. A higher major fails (−9992), a
/// lower one bypasses the newer-version check. At equal major a higher minor
/// generates a warning (2); a higher patch alone does not issue that warning.
#[must_use]
pub fn check_version(file: [i64; 3], library: [i64; 3]) -> VersionCheck {
    if file[0] > library[0] {
        VersionCheck::MajorFailure
    } else if file[0] < library[0] {
        VersionCheck::Bypassed
    } else if file[1] > library[1] {
        VersionCheck::MinorWarning
    } else {
        VersionCheck::Ok
    }
}

/// The future-object outcome (§4.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FutureObjectOutcome {
    /// The type is known: not a future object.
    KnownType,
    /// An unknown type is skipped (`ReadingFutureObject`).
    Skipped,
    /// The unknown data is carried forward for re-saving
    /// (`FutureObjectLoaded`): a known base class can be created.
    CarriedForward,
    /// Skipped with a warning: no base class can be created.
    SkippedWithWarning,
}

/// The future-object handling (§4.2): an object whose type is unknown to
/// this library version is a future object; when a known base class can be
/// created the unknown data is carried forward, otherwise the object is
/// skipped with a warning.
#[must_use]
pub const fn future_object_outcome(
    type_known: bool,
    base_class_creatable: bool,
) -> FutureObjectOutcome {
    if type_known {
        FutureObjectOutcome::KnownType
    } else if base_class_creatable {
        FutureObjectOutcome::CarriedForward
    } else {
        FutureObjectOutcome::SkippedWithWarning
    }
}

/// Whether a JSON/object type mismatch is an error (§4.2): it is not — the
/// object is skipped with a warning.
pub const TYPE_MISMATCH_IS_ERROR: bool = false;

/// The native kind numbers of the named field kinds (Appendix B): the suffix
/// after each equals sign in the tables is the native kind number, never
/// part of a JSON key.
pub const KIND_STRING: u32 = 1;
pub const KIND_NESTED: u32 = 2;
pub const KIND_COLLECTION: u32 = 3;
pub const KIND_ENUM: u32 = 4;
pub const KIND_BOOLEAN: u32 = 5;
pub const KIND_DOUBLE: u32 = 15;
pub const KIND_OBJECT_POINTER: u32 = 16;
pub const KIND_ID: u32 = 21;
pub const KIND_VERSION: u32 = 22;

/// One field descriptor of a default type (Appendix B): the JSON key and the
/// native kind number. Two native names end in one ASCII space (`Attributes `
/// and `Magnitude `); the space is preserved.
pub type FieldDescriptor = (&'static str, u32);

/// One default type and its field table (Appendix B). A dash in the source
/// table means no static names recovered there, so the field list is empty.
/// Base fields can be supplied separately.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DefaultType {
    /// The default type name.
    pub name: &'static str,
    /// The named field descriptors in table order.
    pub fields: &'static [FieldDescriptor],
}

/// The 241 default types with their 771 named field entries (Appendix B).
pub const DEFAULT_TYPES: &[DefaultType] = &[
    DefaultType {
        name: "AdaptiveMeshRefinementSettings",
        fields: &[
            ("MaxNumberOfMeshRefinements", 13),
            ("AdaptiveMeshRefinementThreshold", 15),
            ("RefinementThreshold", 15),
            ("TargetResultComponent", 4),
            ("GlobalRefinement", 5),
            ("Mode", 11),
        ],
    },
    DefaultType {
        name: "AngularAcceleration",
        fields: &[
            ("Magnitude", 15),
            ("DirectionUnitVector", 2),
            ("AxisLocation", 2),
        ],
    },
    DefaultType {
        name: "AngularVelocity",
        fields: &[
            ("Magnitude", 15),
            ("DirectionUnitVector", 2),
            ("AxisLocation", 2),
        ],
    },
    DefaultType {
        name: "ApplicationData",
        fields: &[
            ("Name", 1),
            ("ApplicationName", 1),
            ("Version", 1),
            ("Data", 3),
        ],
    },
    DefaultType {
        name: "ApplicationDataItem",
        fields: &[("Name", 1), ("Value", 17)],
    },
    DefaultType {
        name: "Attribute",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "AttributeAssignment",
        fields: &[("GeometryId", 21), ("Attributes", 3)],
    },
    DefaultType {
        name: "AttributeGeometryAssignment",
        fields: &[("AttributeId", 21), ("GeometryReferences", 3)],
    },
    DefaultType {
        name: "BearingLoad",
        fields: &[("Magnitude", 15), ("Angle", 15), ("DirectionUnitVector", 2)],
    },
    DefaultType {
        name: "BoltConnector",
        fields: &[
            ("BoltHeadLocation", 2),
            ("BoltType", 4),
            ("BoltDiameter", 15),
            ("BoltLength", 15),
            ("HasHeadWasher", 5),
            ("HeadWasherHeight", 15),
            ("HeadWasherDiameter", 15),
            ("NutLocation", 2),
            ("HasNutWasher", 5),
            ("NutWasherHeight", 15),
            ("NutWasherDiameter", 15),
            ("ThreadsLocation", 2),
            ("ThreadLength", 15),
            ("PreloadType", 4),
            ("PreloadValue", 15),
            ("TorqueCoefficient", 15),
            ("Material", 1),
            ("ElasticModulus", 15),
            ("PoissonRatio", 15),
            ("ThermalExpansionCoefficient", 15),
            ("Density", 15),
        ],
    },
    DefaultType {
        name: "Box",
        fields: &[("Center", 2), ("Lengths", 2), ("XAxis", 2), ("ZAxis", 2)],
    },
    DefaultType {
        name: "CircleIdealization",
        fields: &[("Center", 2), ("Radius", 15), ("Normal", 2)],
    },
    DefaultType {
        name: "ComponentMessage",
        fields: &[
            ("MessageId", 1),
            ("MessageType", 4),
            ("MessageSource", 4),
            ("Severity", 4),
            ("Parameters", 3),
            ("DebugInfo", 1),
        ],
    },
    DefaultType {
        name: "ComponentMessageParameterBase",
        fields: &[("Description", 1)],
    },
    DefaultType {
        name: "ConnectorBase",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "Constraint",
        fields: &[
            ("UX", 4),
            ("UY", 4),
            ("UZ", 4),
            ("RX", 4),
            ("RY", 4),
            ("RZ", 4),
            ("CoordinateSystem", 4),
        ],
    },
    DefaultType {
        name: "ConstraintBase",
        fields: &[
            ("ConstraintType", 4),
            ("Name", 1),
            ("Description", 1),
            ("LoadCaseId", 21),
            ("IsVariant", 5),
        ],
    },
    DefaultType {
        name: "ConstraintVariation",
        fields: &[("ConstraintId", 21), ("VariantConstraintId", 3)],
    },
    DefaultType {
        name: "Contact",
        fields: &[
            ("Name", 1),
            ("ContactType", 4),
            ("PenetrationType", 4),
            ("PrimaryGeometryAssignments", 2),
            ("SecondaryGeometryAssignments", 2),
            ("Friction", 15),
            ("ActivationDistance", 15),
            ("CapTolerance", 15),
            ("UseMaxActivationDistance", 5),
            ("StiffnessScalingFactor", 15),
            ("MaxRadialActivationDistance", 15),
            ("MaxNormalActivationDistance", 15),
            ("MaxAllowablePenetrationDistance", 15),
            ("MaxPenetrationSurfaceOffset", 15),
            ("FrictionalStiffness", 15),
            ("ThermalConductance", 15),
            ("MaxAllowableAdjustmentRatio", 15),
            ("FractionOfMaxAllowablePenetration", 15),
            ("MaxAllowableSlip", 15),
        ],
    },
    DefaultType {
        name: "ConvectionLoad",
        fields: &[("Convection", 15), ("AmbientTemperature", 15)],
    },
    DefaultType {
        name: "ConvergenceTable",
        fields: &[("Columns", 3), ("Data", 3)],
    },
    DefaultType {
        name: "CriticalComponentTemperature",
        fields: &[("CriticalComponentTemperature", 15)],
    },
    DefaultType {
        name: "CylinderIdealization",
        fields: &[("Radius", 15), ("AxisStart", 2), ("AxisEnd", 2)],
    },
    DefaultType {
        name: "DampingSettings",
        fields: &[
            ("DampingType", 4),
            ("RayleighDampingMassProportionalAlpha", 15),
            ("RayleighDampingStiffnessProportionalBeta", 15),
        ],
    },
    DefaultType {
        name: "DerivedUnstructuredMesh",
        fields: &[("Parent", 21)],
    },
    DefaultType {
        name: "DesignOutcome",
        fields: &[
            ("SolverVersion", 1),
            ("Geometry", 3),
            ("Meshes", 3),
            ("IsVisible", 5),
        ],
    },
    DefaultType {
        name: "DesignOutcomeBase",
        fields: &[
            ("Type", 4),
            ("Name", 1),
            ("Version", 22),
            ("Description", 1),
            ("SolutionStateVariables", 16),
            ("CreationTime", 23),
        ],
    },
    DefaultType {
        name: "DesignOutcomeExternalFileNameReference",
        fields: &[("FileType", 4), ("FileName", 1)],
    },
    DefaultType {
        name: "DesignOutcomeExternalReferenceBase",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "DesignOutcomeSimulation",
        fields: &[
            ("SequenceNumber", 11),
            ("Plots", 3),
            ("Meshes", 3),
            ("SolveStates", 3),
            ("ExternalReferences", 3),
        ],
    },
    DefaultType {
        name: "Designation",
        fields: &[("DesignationType", 4), ("GeometryReferences", 3)],
    },
    DefaultType {
        name: "DesignationAssignment",
        fields: &[("GeometryId", 21), ("Designations", 3)],
    },
    DefaultType {
        name: "DesignationGDGeometryFluid",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "DesignationGenerativeDesignGeometry",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "DesignationSimulationGeometry",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "Dim3Int64",
        fields: &[("I", 12), ("J", 12), ("K", 12)],
    },
    DefaultType {
        name: "ElementDeletionCriteria",
        fields: &[
            ("Name", 1),
            ("ElementDeletionCriteriaType", 4),
            ("Value", 15),
        ],
    },
    DefaultType {
        name: "EventSimulation",
        fields: &[
            ("SolveType", 13),
            ("NumberOfQuasiStaticSteps", 13),
            ("TotalEventDuration", 15),
            ("NumberOfResultIntervals", 13),
            ("NumberOfSaveHistoryIntervals", 13),
            ("NumberOfSaveHistoryRestartIntervals", 13),
            ("Heartbeat", 13),
            ("TimeStepReductionFactor", 15),
        ],
    },
    DefaultType {
        name: "FlowVelocityLoad",
        fields: &[("Magnitude", 15), ("DirectionUnitVector", 2)],
    },
    DefaultType {
        name: "ForceLoad",
        fields: &[
            ("Magnitude", 15),
            ("DirectionUnitVector", 2),
            ("ActAlongNormal", 5),
            ("LimitTarget", 16),
            ("PerEntity", 5),
        ],
    },
    DefaultType {
        name: "Geometry",
        fields: &[
            ("Name", 1),
            ("Description", 1),
            ("Filename", 1),
            ("Component", 18),
            ("ExternalGeometry", 20),
            ("Mesh", 16),
            ("ParentGeometry", 3),
        ],
    },
    DefaultType {
        name: "GeometryAssignment",
        fields: &[("GeometryId", 21), ("GeometryComponents", 3)],
    },
    DefaultType {
        name: "GeometryIdealizationBase",
        fields: &[],
    },
    DefaultType {
        name: "GeometryParameters",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "GeometryParent",
        fields: &[("GeometryId", 21), ("Data", 16)],
    },
    DefaultType {
        name: "GeometryParentDataBase",
        fields: &[],
    },
    DefaultType {
        name: "GeometryParentThickenData",
        fields: &[("Thickness", 15), ("Surfaces", 3), ("Body", 12)],
    },
    DefaultType {
        name: "GeometryReference",
        fields: &[
            ("Type", 4),
            ("GeometryComponentId", 13),
            ("Idealization", 16),
        ],
    },
    DefaultType {
        name: "GeometryReferenceEdge",
        fields: &[("EdgePoints", 3)],
    },
    DefaultType {
        name: "GeometryReferencePoint",
        fields: &[("Point", 2)],
    },
    DefaultType {
        name: "GeometryReferenceUV",
        fields: &[("U", 14), ("V", 14)],
    },
    DefaultType {
        name: "GeometryVariation",
        fields: &[("TransformationsIds", 3)],
    },
    DefaultType {
        name: "GravityLoad",
        fields: &[("IsOn", 5), ("Magnitude", 15), ("DirectionUnitVector", 2)],
    },
    DefaultType {
        name: "HeatPowerLoad",
        fields: &[("Magnitude", 15)],
    },
    DefaultType {
        name: "HeatSink",
        fields: &[
            ("DirectionUnitVector", 2),
            ("FinGapSize", 15),
            ("Simplify", 5),
        ],
    },
    DefaultType {
        name: "HeatSourceLoad",
        fields: &[("Heat", 15)],
    },
    DefaultType {
        name: "HydrostaticPressureLoad",
        fields: &[("FluidName", 1), ("FluidDensity", 15), ("Location", 2)],
    },
    DefaultType {
        name: "IndependentVariable",
        fields: &[("Name", 4), ("Unit", 1), ("Value", 14)],
    },
    DefaultType {
        name: "InjectionLocation",
        fields: &[
            ("MaterialTsetId", 21),
            ("MaterialId", 21),
            ("Attributes", 3),
        ],
    },
    DefaultType {
        name: "InjectionLocationRealised",
        fields: &[("XYZ", 2), ("Normal", 2)],
    },
    DefaultType {
        name: "InjectionMoldingMessageParameter",
        fields: &[("UnitCategory", 4), ("DataString", 1), ("DataNumber", 15)],
    },
    DefaultType {
        name: "InjectionMoldingParameterBase",
        fields: &[("InjectionMoldingParameterType", 4)],
    },
    DefaultType {
        name: "InjectionMoldingProcessSetting",
        fields: &[("SettingType", 4), ("Value", 15)],
    },
    DefaultType {
        name: "InjectionMoldingProfile",
        fields: &[("InjectionMoldingProfileType", 4), ("Profile", 3)],
    },
    DefaultType {
        name: "InternalHeatLoad",
        fields: &[("Heat", 15), ("TemperatureDependent", 3)],
    },
    DefaultType {
        name: "LinearAcceleration",
        fields: &[("Magnitude", 15), ("DirectionUnitVector", 2)],
    },
    DefaultType {
        name: "LinearBuckling",
        fields: &[("NumberOfModes", 13)],
    },
    DefaultType {
        name: "LinearStaticStress",
        fields: &[("IsRigidBody", 5)],
    },
    DefaultType {
        name: "LinearVelocity",
        fields: &[("VelocityComponents", 2)],
    },
    DefaultType {
        name: "LoadBase",
        fields: &[
            ("Name", 1),
            ("Description", 1),
            ("LoadCaseId", 21),
            ("LoadType", 4),
            ("IsVariant", 5),
        ],
    },
    DefaultType {
        name: "LoadCase",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "LoadVariation",
        fields: &[("OriginalLoadId", 21), ("VariantLoadIds", 3)],
    },
    DefaultType {
        name: "LocalMeshRefinement",
        fields: &[("Name", 1), ("AverageSize", 15)],
    },
    DefaultType {
        name: "LocalStateVariableBase",
        fields: &[("Name", 1), ("Description", 1), ("OptimizationLimitId", 21)],
    },
    DefaultType {
        name: "LocalStateVariableDisplacement",
        fields: &[("DisplacementVector", 2)],
    },
    DefaultType {
        name: "MassParticipationFactors",
        fields: &[
            ("Mode", 3),
            ("Frequency", 3),
            ("MassParticipationFactorX", 3),
            ("MassParticipationFactorY", 3),
            ("MassParticipationFactorZ", 3),
        ],
    },
    DefaultType {
        name: "Material",
        fields: &[
            ("Name", 1),
            ("Description", 1),
            ("Mechanical", 2),
            ("Thermal", 2),
            ("Specific", 16),
            ("Appearance", 16),
            ("Fluid", 16),
            ("EnglishName", 1),
            ("Manufacturing", 16),
            ("TemperatureDependant", 16),
            ("Physical", 16),
        ],
    },
    DefaultType {
        name: "MaterialAppearance",
        fields: &[
            ("LibraryId", 1),
            ("ProteinId", 1),
            ("ExternalAppearance", 20),
        ],
    },
    DefaultType {
        name: "MaterialFluid",
        fields: &[("Behavior", 16)],
    },
    DefaultType {
        name: "MaterialFluidBehaviorBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialFluidBehaviorIsotropic",
        fields: &[
            ("DynamicViscosity", 15),
            ("GasConstant", 15),
            ("DensityCorrelationCoefficients", 3),
        ],
    },
    DefaultType {
        name: "MaterialManufacturing",
        fields: &[("ProcessConditionsTypes", 3)],
    },
    DefaultType {
        name: "MaterialMechanical",
        fields: &[("Behavior", 16)],
    },
    DefaultType {
        name: "MaterialMechanicalBehaviorBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialMechanicalBehaviorIsotropic",
        fields: &[
            ("Density", 15),
            ("YoungModulus", 15),
            ("PoissonRatio", 15),
            ("ShearModulus", 15),
        ],
    },
    DefaultType {
        name: "MaterialMechanicalBehaviorOrthotropic",
        fields: &[
            ("Density", 15),
            ("YoungModulusX", 15),
            ("YoungModulusY", 15),
            ("YoungModulusZ", 15),
            ("PoissonRatioX", 15),
            ("PoissonRatioY", 15),
            ("PoissonRatioZ", 15),
            ("ShearModulusX", 15),
            ("ShearModulusY", 15),
            ("ShearModulusZ", 15),
        ],
    },
    DefaultType {
        name: "MaterialPhysical",
        fields: &[("Advanced", 16), ("AssetId", 1), ("LibraryId", 1)],
    },
    DefaultType {
        name: "MaterialPhysicalAdvancedBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialPhysicalAdvancedIsotropicBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialPhysicalElastic",
        fields: &[("StrainStressData", 3)],
    },
    DefaultType {
        name: "MaterialPhysicalElastoplastic",
        fields: &[
            ("TangentModulus", 15),
            ("HardeningRule", 4),
            ("YieldCriterion", 4),
            ("InitialYieldStress", 15),
            ("InternalFrictionAngle", 15),
        ],
    },
    DefaultType {
        name: "MaterialPhysicalHyperelastic",
        fields: &[
            ("ExperimentalDataType", 4),
            ("ConstantA01", 15),
            ("ConstantA10", 15),
            ("ConstantD1", 15),
            ("IsSimpleTensionCompression", 5),
            ("SimpleTensionCompressionData", 3),
            ("IsPureVolumetricCompression", 5),
            ("PureVolumetricCompressionData", 3),
            ("IsSimpleShear", 5),
            ("SimpleShearData", 3),
            ("IsPureShear", 5),
            ("PureShearData", 3),
            ("IsEquibiaxialTensor", 5),
            ("EquibiaxialTensorData", 3),
        ],
    },
    DefaultType {
        name: "MaterialPhysicalPlastic",
        fields: &[
            ("StrainStressData", 3),
            ("HardeningRule", 4),
            ("YieldCriterion", 4),
            ("InitialYieldStress", 15),
            ("InternalFrictionAngle", 15),
        ],
    },
    DefaultType {
        name: "MaterialSpecificBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialSpecificConcrete",
        fields: &[
            ("Compression", 15),
            ("ShearStressModification", 15),
            ("Lightweight", 5),
            ("YieldStrength", 15),
            ("TensileStrength", 15),
        ],
    },
    DefaultType {
        name: "MaterialSpecificMetal",
        fields: &[
            ("YieldStrength", 15),
            ("TensileStrength", 15),
            ("ThermallyTreated", 5),
        ],
    },
    DefaultType {
        name: "MaterialSpecificThermoplastic",
        fields: &[
            ("Attributes", 3),
            ("MinimumMoldTemperature", 15),
            ("MaximumMoldTemperature", 15),
            ("RecommendedMoldTemperature", 15),
            ("MinimumMeltTemperature", 15),
            ("MaximumMeltTemperature", 15),
            ("RecommendedMeltTemperature", 15),
            ("EnergyIndicator", 10),
            ("FillingQuality", 10),
            ("PackingQuality", 10),
            ("WarpageQuality", 10),
            ("FamilyName", 1),
            ("GradeCode", 1),
            ("Supplier", 1),
            ("Structure", 1),
            ("Manufacturer", 1),
            ("TradeName", 1),
            ("FamilyAbbreviation", 1),
            ("Filler", 1),
        ],
    },
    DefaultType {
        name: "MaterialTemperatureDependant",
        fields: &[("Behavior", 16)],
    },
    DefaultType {
        name: "MaterialTemperatureDependantBehaviorBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialTemperatureDependantBehaviorIsotropic",
        fields: &[
            ("Density", 3),
            ("SpecificHeat", 3),
            ("ThermalConductivity", 3),
            ("ThermalExpansionCoefficient", 3),
            ("YoungModulus", 3),
            ("PoissonRatio", 3),
            ("YieldStrength", 3),
            ("UltimateTensileStrength", 3),
            ("ShearModulus", 3),
        ],
    },
    DefaultType {
        name: "MaterialThermal",
        fields: &[
            ("ExpansionCoeficient", 15),
            ("TransmitsLight", 5),
            ("Behavior", 16),
            ("StressFreeReferenceTemperature", 15),
        ],
    },
    DefaultType {
        name: "MaterialThermalBehaviorBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialThermalBehaviorIsotropic",
        fields: &[
            ("ThermalConductivity", 15),
            ("SpecificHeat", 15),
            ("Emissivity", 15),
            ("Permeability", 15),
            ("Porosity", 15),
            ("Reflectivity", 15),
            ("ElectricalResistivity", 15),
        ],
    },
    DefaultType {
        name: "MaterialThermalBehaviorOrthotropic",
        fields: &[
            ("ThermalConductivityX", 15),
            ("ThermalConductivityY", 15),
            ("ThermalConductivityZ", 15),
            ("SpecificHeat", 15),
            ("Emissivity", 15),
            ("Permeability", 15),
            ("Porosity", 15),
            ("Reflectivity", 15),
            ("ElectricalResistivity", 15),
        ],
    },
    DefaultType {
        name: "MaterialVariation",
        fields: &[("MaterialId", 21)],
    },
    DefaultType {
        name: "MeshBase",
        fields: &[("MeshType", 4), ("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "MeshBlock",
        fields: &[
            ("Name", 1),
            ("Description", 1),
            ("BlockType", 4),
            ("Components", 12),
            ("StartIndex", 12),
            ("NumberOfTuples", 12),
            ("Fields", 3),
        ],
    },
    DefaultType {
        name: "MeshEncodingBase",
        fields: &[("EncodingType", 4)],
    },
    DefaultType {
        name: "MeshField",
        fields: &[
            ("Name", 1),
            ("Description", 1),
            ("FieldType", 4),
            ("Components", 12),
            ("DataType", 4),
            ("Data", 19),
            ("TopologyType", 4),
            ("Encoding", 16),
            ("NumberOfTuples", 12),
            ("DataLocation", 10),
            ("UnitCategory", 4),
        ],
    },
    DefaultType {
        name: "MeshRunLengthEncoding",
        fields: &[("DataType", 4), ("DataRuns", 19)],
    },
    DefaultType {
        name: "MeshSet",
        fields: &[("GeometryReference", 21)],
    },
    DefaultType {
        name: "MeshSettingsVariablesBase",
        fields: &[("Type", 4), ("Data", 17)],
    },
    DefaultType {
        name: "MeshSettingsVariablesFEACS",
        fields: &[
            ("AbsoluteSize", 15),
            ("ConformingShellMeshAtContacts", 11),
            ("GenerateQuadMeshForShells", 5),
            ("GenerateMixedMesh", 5),
            ("GenerateHexMesh", 5),
            ("EnablePartBased", 5),
            ("GradingFactor", 15),
            ("MeshElementOrderType", 4),
            ("KeepElementsCurved", 5),
            ("MaxAspectRatio", 15),
            ("MaxTurnAngle", 15),
            ("MeshSizeFraction", 15),
            ("MeshSizeFractionInShells", 15),
            ("MinSizeFraction", 15),
        ],
    },
    DefaultType {
        name: "MeshSparseEncoding",
        fields: &[("DefaultValue", 15), ("DataType", 4), ("Data", 19)],
    },
    DefaultType {
        name: "ModalFrequencies",
        fields: &[
            ("IsNumberOfModesOn", 5),
            ("NumberOfModes", 13),
            ("FrequencyRangeUpper", 15),
            ("FrequencyRangeLower", 15),
            ("IsComputePreloadedModes", 5),
        ],
    },
    DefaultType {
        name: "MomentLoad",
        fields: &[("Magnitude", 15), ("DirectionUnitVector", 2)],
    },
    DefaultType {
        name: "MultiBlockMesh",
        fields: &[("Nodes", 2), ("Elements", 2), ("Blocks", 3), ("Fields", 3)],
    },
    DefaultType {
        name: "NonlinearStaticStress",
        fields: &[("NumberOfSteps", 13), ("IsRigidBodyModes", 5)],
    },
    DefaultType {
        name: "OptimizationBucklingSafetyFactorLimit",
        fields: &[("SafetyFactor", 15)],
    },
    DefaultType {
        name: "OptimizationDisplacementLimit",
        fields: &[
            ("HasMaximumX", 5),
            ("HasMaximumY", 5),
            ("HasMaximumZ", 5),
            ("MaximumX", 15),
            ("MaximumY", 15),
            ("MaximumZ", 15),
            ("DisplacementType", 4),
        ],
    },
    DefaultType {
        name: "OptimizationLimitBase",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "OptimizationModalFrequencyLimit",
        fields: &[("MinimumFrequency", 15)],
    },
    DefaultType {
        name: "OptimizationObjectiveBase",
        fields: &[("OptimizationLimits", 3)],
    },
    DefaultType {
        name: "OptimizationObjectiveMassTarget",
        fields: &[
            ("SafetyFactor", 15),
            ("TargetMassReductionPercentage", 15),
            ("TargetMass", 15),
        ],
    },
    DefaultType {
        name: "OptimizationObjectiveMaximizeStiffness",
        fields: &[
            ("SafetyFactor", 15),
            ("TargetMassReductionPercentage", 15),
            ("TargetMass", 15),
        ],
    },
    DefaultType {
        name: "OptimizationObjectiveMinimizeFluidVolume",
        fields: &[("TargetPressureDrop", 15)],
    },
    DefaultType {
        name: "OptimizationObjectiveMinimizeMass",
        fields: &[("SafetyFactor", 15)],
    },
    DefaultType {
        name: "OptimizationObjectiveMinimizePressureDrop",
        fields: &[
            ("TargetVolumeReductionPercentage", 15),
            ("TargetVolume", 15),
        ],
    },
    DefaultType {
        name: "OptimizationVariation",
        fields: &[("OptimizationObjectiveId", 21)],
    },
    DefaultType {
        name: "PairFloat64",
        fields: &[("First", 15), ("Second", 15)],
    },
    DefaultType {
        name: "Plane3d",
        fields: &[("Distance", 15), ("Normal", 2)],
    },
    DefaultType {
        name: "Point2d",
        fields: &[("X", 15), ("Y", 15)],
    },
    DefaultType {
        name: "Point3d",
        fields: &[("X", 15), ("Y", 15), ("Z", 15)],
    },
    DefaultType {
        name: "PointMass",
        fields: &[
            ("Mass", 15),
            ("Distance", 2),
            ("Bodies", 3),
            ("Name", 1),
            ("PointMassType", 4),
        ],
    },
    DefaultType {
        name: "PointVectorsPlane3d",
        fields: &[("Centroid", 2), ("XAxis", 2), ("ZAxis", 2)],
    },
    DefaultType {
        name: "PortTransition",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "PortTransitionVariation",
        fields: &[("PortTransitionId", 21)],
    },
    DefaultType {
        name: "PrescribedDisplacementConstraint",
        fields: &[("Displacement", 2)],
    },
    DefaultType {
        name: "PrescribedRotationConstraint",
        fields: &[
            ("PrescribedRotationType", 4),
            ("Angle", 2),
            ("RotationalVelocity", 2),
            ("RotationalAcceleration", 2),
            ("MultiplierCurveData", 3),
        ],
    },
    DefaultType {
        name: "PrescribedTranslationConstraint",
        fields: &[
            ("PrescribedTranslationType", 4),
            ("Velocity", 2),
            ("Acceleration", 2),
            ("MultiplierCurveData", 3),
        ],
    },
    DefaultType {
        name: "PreserveBoundary",
        fields: &[("Name", 1), ("PreserveType", 16)],
    },
    DefaultType {
        name: "PressureLoad",
        fields: &[("Magnitude", 15)],
    },
    DefaultType {
        name: "ProblemDefinitionStudy",
        fields: &[
            ("ShapeGenerationSetup", 2),
            ("VariationSpecification", 2),
            ("StudyOptimizationData", 2),
        ],
    },
    DefaultType {
        name: "ProblemDefinitionStudyBase",
        fields: &[
            ("Type", 4),
            ("Name", 1),
            ("Description", 1),
            ("Version", 22),
            ("SolverStudies", 3),
            ("SolutionParameters", 3),
            ("AttributesAssignment", 3),
            ("DesignationsAssignment", 3),
            ("Attributes ", 3),
        ],
    },
    DefaultType {
        name: "ProblemDefinitionStudySimulation",
        fields: &[
            ("Loads", 3),
            ("LoadCases", 3),
            ("GravityLoad", 2),
            ("Constraints", 3),
            ("Materials", 3),
            ("MeshSettingsVariables", 16),
            ("VolumetricModels", 3),
        ],
    },
    DefaultType {
        name: "ProcessConditions",
        fields: &[
            ("MinimumWallThickness", 15),
            ("MaximumOverhangAngle", 15),
            ("MakeDirection", 2),
        ],
    },
    DefaultType {
        name: "ProcessConditionsAdditive",
        fields: &[],
    },
    DefaultType {
        name: "ProcessConditionsBase",
        fields: &[("Type", 4), ("ProductionVolume", 13)],
    },
    DefaultType {
        name: "ProcessConditionsCutting",
        fields: &[("CuttingDirection", 2)],
    },
    DefaultType {
        name: "ProcessConditionsDieCasting",
        fields: &[
            ("DieCastingDraftAngle", 15),
            ("DieCastingEjectionDirections", 3),
            ("DieCastingMinimumThickness", 15),
            ("DieCastingMaximumThickness", 15),
            ("DieCastingDraftType", 4),
            ("DieCastingMaxThicknessType", 4),
        ],
    },
    DefaultType {
        name: "ProcessConditionsFrame",
        fields: &[],
    },
    DefaultType {
        name: "ProcessConditionsMilling",
        fields: &[
            ("MillingType", 4),
            ("ToolDiameter", 15),
            ("HeadDiameter", 15),
            ("ToolLength", 15),
            ("MillingDirections", 3),
            ("ToolCornerRadius", 15),
            ("MinimumMaterialThickness", 15),
        ],
    },
    DefaultType {
        name: "ProcessConditionsUnrestricted",
        fields: &[],
    },
    DefaultType {
        name: "ProcessConditionsVariation",
        fields: &[("ProcessConditionsId", 21)],
    },
    DefaultType {
        name: "Project",
        fields: &[],
    },
    DefaultType {
        name: "ProjectBase",
        fields: &[
            ("Type", 4),
            ("Name", 1),
            ("Description", 1),
            ("Version", 22),
            ("ProblemDefinitionStudies", 3),
            ("Geometry", 3),
            ("ApplicationData", 3),
            ("Thumbnail", 20),
        ],
    },
    DefaultType {
        name: "ProjectSimulation",
        fields: &[],
    },
    DefaultType {
        name: "RadiationLoad",
        fields: &[
            ("Absorptivity", 15),
            ("Emissivity", 15),
            ("AmbientTemperature", 15),
        ],
    },
    DefaultType {
        name: "RemoteConstraint",
        fields: &[("Position", 2)],
    },
    DefaultType {
        name: "RemoteForceLoad",
        fields: &[
            ("Magnitude", 15),
            ("DirectionUnitVector", 2),
            ("Position", 2),
        ],
    },
    DefaultType {
        name: "RemoteMomentLoad",
        fields: &[("Position", 2)],
    },
    DefaultType {
        name: "RequestedResults",
        fields: &[("Results", 3)],
    },
    DefaultType {
        name: "ResultMeshField",
        fields: &[
            ("ParentMesh", 21),
            ("SummaryData", 14),
            ("NullValue", 14),
            ("Layers", 10),
        ],
    },
    DefaultType {
        name: "RigidBody",
        fields: &[],
    },
    DefaultType {
        name: "RigidBodyConnector",
        fields: &[
            ("ConnectorType", 4),
            ("GridPoint", 2),
            ("Entities", 3),
            ("UX", 4),
            ("UY", 4),
            ("UZ", 4),
            ("RX", 4),
            ("RY", 4),
            ("RZ", 4),
        ],
    },
    DefaultType {
        name: "ScalarisUniqueObject",
        fields: &[("Id", 1)],
    },
    DefaultType {
        name: "ShapeGenerationSetup",
        fields: &[
            ("Loads", 3),
            ("LoadCases", 3),
            ("GravityLoad", 2),
            ("Constraints", 3),
            ("Materials", 3),
            ("Transformations", 3),
            ("OptimizationObjectives", 3),
            ("ProcessesConditions", 3),
            ("PortTransitions", 3),
        ],
    },
    DefaultType {
        name: "ShapeOptimization",
        fields: &[
            ("OptimizationIterationTolerance", 15),
            ("IsRigidBodyModes", 5),
            ("MassTarget", 15),
            ("VolumeFraction", 15),
            ("MaximizeStiffness", 5),
            ("IsPreserveLCEntityBoundaries", 5),
            ("MinimumMemberSize", 15),
        ],
    },
    DefaultType {
        name: "ShapeOptimizationSymmetryPlanes",
        fields: &[("Name", 1), ("PlaneTypes", 3), ("PlaneCenterAndAxis", 2)],
    },
    DefaultType {
        name: "ShellSettings",
        fields: &[("Thickness", 15)],
    },
    DefaultType {
        name: "SimulationParameterBase",
        fields: &[("SimulationParameterType", 4)],
    },
    DefaultType {
        name: "SimulationPlot",
        fields: &[("TimeSeries", 5), ("Time", 14)],
    },
    DefaultType {
        name: "SimulationPlotBase",
        fields: &[
            ("Name", 1),
            ("Meshes", 3),
            ("Results", 3),
            ("DisplayTypes", 3),
            ("IndependentVariables", 3),
        ],
    },
    DefaultType {
        name: "SimulationPlotSegmented",
        fields: &[
            ("NumberOfLevels", 11),
            ("DescriptionsOfLevels", 3),
            ("PercentagesOfLevels", 3),
            ("AdviceStrings", 3),
            ("PercentagesOfAdviceStrings", 3),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesBase",
        fields: &[("Type", 4), ("Data", 17)],
    },
    DefaultType {
        name: "SolutionStateVariablesBeamer",
        fields: &[
            ("MinimumMemberDiameter", 15),
            ("MaximumMemberDiameter", 15),
            ("MinimumMemberLength", 15),
            ("MaximumMemberLength", 15),
            ("MinimumBucklingFactorOfSafety", 15),
            ("FrameDensity", 15),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesCFD",
        fields: &[
            ("MaximumTemperature", 15),
            ("Temperatures", 3),
            ("MaximumTemperaturePerBody", 3),
            ("AnalysisStopCriterion", 4),
            ("NumberOfSolvedIterations", 10),
            ("GlobalMassBalance", 15),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesDreamer",
        fields: &[],
    },
    DefaultType {
        name: "SolutionStateVariablesFluid",
        fields: &[
            ("Material", 1),
            ("Volume", 15),
            ("PressureDrop", 15),
            ("MinimalPressure", 15),
            ("MaximalPressure", 15),
            ("MinimalVelocity", 15),
            ("MaximalVelocity", 15),
            ("VorticityPercentage", 15),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesFreezer",
        fields: &[],
    },
    DefaultType {
        name: "SolutionStateVariablesLS3",
        fields: &[
            ("BucklingSafetyFactor", 15),
            ("BucklingCriticalLoadCases", 3),
            ("Frequency", 15),
            ("MaximumGlobalDisplacementX", 15),
            ("MaximumGlobalDisplacementY", 15),
            ("MaximumGlobalDisplacementZ", 15),
            ("LocalStateVariables", 3),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesLS3Fluid",
        fields: &[],
    },
    DefaultType {
        name: "SolutionStateVariablesNastranTO",
        fields: &[
            ("Frequency", 15),
            ("MaximumGlobalDisplacementX", 15),
            ("MaximumGlobalDisplacementY", 15),
            ("MaximumGlobalDisplacementZ", 15),
            ("BucklingSafetyFactor", 15),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesStructural",
        fields: &[
            ("Mass", 15),
            ("MinimumFactorOfSafety", 15),
            ("Material", 1),
            ("Volume", 15),
            ("MaximumVonMisesStress", 15),
            ("MaximumDisplacement", 15),
            ("MaximumOverhangAngle", 15),
            ("MinimumMemberThickness", 15),
        ],
    },
    DefaultType {
        name: "Solver",
        fields: &[("SolverParameters", 3)],
    },
    DefaultType {
        name: "SolverBase",
        fields: &[("Name", 1)],
    },
    DefaultType {
        name: "SolverBeamer",
        fields: &[
            ("NodesDensity", 15),
            ("MinimumDiameter", 15),
            ("SectionType", 4),
            ("MaterialId", 21),
        ],
    },
    DefaultType {
        name: "SolverCFD",
        fields: &[
            ("NumberOfIterations", 10),
            ("AnalysisType", 4),
            ("ResolutionType", 4),
            ("Resolution", 15),
            ("EnvironmentTemperature", 15),
            ("MaterialId", 21),
            ("BoundingBoxType", 4),
            ("BoundingBoxPercent", 15),
            ("BoundingBoxMin", 10),
            ("GPU", 5),
        ],
    },
    DefaultType {
        name: "SolverDreamer",
        fields: &[
            ("Resolution", 15),
            ("ResolutionType", 4),
            ("MaterialId", 21),
            ("SymmetryPlanes", 3),
        ],
    },
    DefaultType {
        name: "SolverFreezer",
        fields: &[
            ("Resolution", 15),
            ("ResolutionType", 4),
            ("MaterialId", 21),
            ("SymmetryPlanes", 3),
            ("SolverType", 4),
        ],
    },
    DefaultType {
        name: "SolverInjectionMolding",
        fields: &[("AnalysisType", 4), ("ProcessParameters", 3)],
    },
    DefaultType {
        name: "SolverLS3",
        fields: &[
            ("Resolution", 15),
            ("ResolutionType", 4),
            ("MaterialId", 21),
            ("SymmetryPlanes", 3),
            ("WorkflowType", 4),
            ("PreventRigidBodyMotion", 5),
            ("PortTransitionId", 21),
            ("MaterialReductionOnly", 5),
        ],
    },
    DefaultType {
        name: "SolverNastranTO",
        fields: &[
            ("Resolution", 15),
            ("ResolutionType", 4),
            ("MaterialId", 21),
            ("PreventRigidBodyMotion", 5),
            ("SymmetryPlanes", 3),
        ],
    },
    DefaultType {
        name: "SolverParameterAlternativeOutcomes",
        fields: &[("GenerateMultipleOutcomes", 5)],
    },
    DefaultType {
        name: "SolverParameterBase",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "SolverParameterCFDAnalysis",
        fields: &[("AnalysisType", 4)],
    },
    DefaultType {
        name: "SolverParameterEnvironmentTemperature",
        fields: &[("Value", 15)],
    },
    DefaultType {
        name: "SolverParameterFreezerAnalysis",
        fields: &[("SolverType", 4)],
    },
    DefaultType {
        name: "SolverParameterInertialRelief",
        fields: &[("Value", 5)],
    },
    DefaultType {
        name: "SolverParameterInjectionMoldingAnalysis",
        fields: &[("AnalysisType", 4), ("ProcessParameters", 3)],
    },
    DefaultType {
        name: "SolverParameterMaterialId",
        fields: &[("MaterialId", 21)],
    },
    DefaultType {
        name: "SolverParameterMaterialReductionOnly",
        fields: &[("Value", 5)],
    },
    DefaultType {
        name: "SolverParameterMaximumElementLength",
        fields: &[("Value", 15)],
    },
    DefaultType {
        name: "SolverParameterNodesDensity",
        fields: &[("NodesDensity", 15)],
    },
    DefaultType {
        name: "SolverParameterNumberOfIterations",
        fields: &[("NumberOfIterations", 10)],
    },
    DefaultType {
        name: "SolverParameterResolution",
        fields: &[("Resolution", 15), ("ResolutionType", 4)],
    },
    DefaultType {
        name: "SolverParameterSectionDiameters",
        fields: &[("OuterDiametersPreferred", 3), ("OuterDiametersAll", 3)],
    },
    DefaultType {
        name: "SolverParameterTypeOfSection",
        fields: &[("SectionType", 4)],
    },
    DefaultType {
        name: "SolverStudy",
        fields: &[
            ("OptimizationObjective", 16),
            ("ProcessConditions", 16),
            ("PortTransitions", 3),
        ],
    },
    DefaultType {
        name: "SolverStudyBase",
        fields: &[
            ("Type", 4),
            ("Name", 1),
            ("Description", 1),
            ("Version", 22),
            ("DesignOutcomes", 3),
        ],
    },
    DefaultType {
        name: "SolverStudyInjectionMolding",
        fields: &[("SdyFile", 20)],
    },
    DefaultType {
        name: "SolverStudySimulation",
        fields: &[
            ("GeneratorVersion", 1),
            ("Geometry", 3),
            ("Transformations", 3),
            ("Loads", 3),
            ("LoadCases", 3),
            ("GravityLoad", 2),
            ("Constraints", 3),
            ("Materials", 3),
            ("SolutionParameters", 3),
            ("AttributesAssignment", 3),
            ("DesignationsAssignment", 3),
            ("Status", 4),
            ("ErrorMessage", 1),
            ("Attributes", 3),
            ("SolverMessages", 3),
            ("Convergence", 16),
            ("MassParticipationFactors", 16),
        ],
    },
    DefaultType {
        name: "Sphere",
        fields: &[("Radius", 15), ("Center", 2)],
    },
    DefaultType {
        name: "SteadyThermal",
        fields: &[("GlobalInitialTemperature", 15)],
    },
    DefaultType {
        name: "StructuralSimulationPlot",
        fields: &[
            ("LoadCaseId", 21),
            ("StepSeries", 5),
            ("Step", 11),
            ("MinimumValue", 15),
            ("MaximumValue", 15),
        ],
    },
    DefaultType {
        name: "StructuredMesh",
        fields: &[
            ("Origin", 2),
            ("Dimension", 2),
            ("Spacing", 2),
            ("ElementType", 4),
            ("NodesPerElement", 12),
            ("Fields", 3),
        ],
    },
    DefaultType {
        name: "StudyOptimizationData",
        fields: &[("InitialShapeVolume", 15)],
    },
    DefaultType {
        name: "SurfaceContactSettings",
        fields: &[("Tolerance", 15), ("ShellGapToleranceRatio", 15)],
    },
    DefaultType {
        name: "SurfaceMesh",
        fields: &[("Nodes", 2), ("Elements", 2), ("Fields", 3)],
    },
    DefaultType {
        name: "Tcode",
        fields: &[("TcodeId", 11), ("Description", 1), ("Values", 3)],
    },
    DefaultType {
        name: "TcodeEdit",
        fields: &[
            ("Name", 1),
            ("Units", 3),
            ("Labels", 3),
            ("DisplayFormats", 3),
            ("Defaults", 3),
            ("MinimumValue", 3),
            ("MinimumValueLessThanEqualTo", 3),
            ("MaximumValue", 3),
            ("MaximumValueGreaterThanEqualTo", 3),
        ],
    },
    DefaultType {
        name: "Temperature",
        fields: &[("Temperature", 15)],
    },
    DefaultType {
        name: "TemperatureLoad",
        fields: &[("Temperature", 15)],
    },
    DefaultType {
        name: "ThermalStress",
        fields: &[
            ("DefaultStressFreeReferenceTemperature", 15),
            ("IsRigidBodyModes", 5),
        ],
    },
    DefaultType {
        name: "TotalHeatGenerationLoad",
        fields: &[("Magnitude ", 15), ("TemperatureDependent", 3)],
    },
    DefaultType {
        name: "TransformationBase",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "TransformationOffset",
        fields: &[("Value", 15)],
    },
    DefaultType {
        name: "TransformationSymmetryPlane",
        fields: &[("SymmetryPlane", 2)],
    },
    DefaultType {
        name: "TransformationTranslation",
        fields: &[("Vector", 2)],
    },
    DefaultType {
        name: "TransientForceLoad",
        fields: &[("MultiplierCurveData", 3)],
    },
    DefaultType {
        name: "TransientPressureLoad",
        fields: &[("MultiplierCurveData", 3)],
    },
    DefaultType {
        name: "Tset",
        fields: &[
            ("TsetId", 11),
            ("TsetSubId", 11),
            ("Description", 1),
            ("Name", 1),
            ("Tcodes", 3),
        ],
    },
    DefaultType {
        name: "UnstructuredMesh",
        fields: &[("Nodes", 2), ("Elements", 2), ("Fields", 3)],
    },
    DefaultType {
        name: "Variation",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "VariationSpecification",
        fields: &[
            ("GeometryVariations", 3),
            ("LoadVariations", 3),
            ("ConstraintVariations", 3),
            ("MaterialVariations", 3),
            ("OptimizationVariations", 3),
            ("ProcessConditionsVariations", 3),
            ("PortTransitionVariations", 3),
        ],
    },
    DefaultType {
        name: "Vector3d",
        fields: &[("X", 15), ("Y", 15), ("Z", 15)],
    },
    DefaultType {
        name: "Vent",
        fields: &[("PassRatio", 15), ("GapSize", 15), ("Simplify", 5)],
    },
    DefaultType {
        name: "VisualSurface",
        fields: &[("Attributes", 3)],
    },
    DefaultType {
        name: "VolumetricFlowSource",
        fields: &[
            ("FlowRate", 15),
            ("Simplify", 5),
            ("DirectionUnitVector", 2),
        ],
    },
    DefaultType {
        name: "VolumetricModel",
        fields: &[("FileEncodingType", 4), ("File", 20)],
    },
    DefaultType {
        name: "VolumetricModelBase",
        fields: &[
            ("ModelType", 4),
            ("Name", 1),
            ("Description", 1),
            ("Version", 1),
        ],
    },
];

#[cfg(test)]
mod tests {
    use super::*;

    fn find(name: &str) -> &'static DefaultType {
        DEFAULT_TYPES.iter().find(|t| t.name == name).unwrap()
    }

    #[test]
    fn table_counts_match_the_inventory() {
        // 241 default types with 771 named entries across the tables.
        assert_eq!(DEFAULT_TYPES.len(), 241);
        let total: usize = DEFAULT_TYPES.iter().map(|t| t.fields.len()).sum();
        assert_eq!(total, 771);
    }

    #[test]
    fn space_ending_native_names_are_preserved() {
        // ProblemDefinitionStudyBase carries `Attributes ` (kind 3) with its
        // trailing space before the equals sign.
        let pdb = find("ProblemDefinitionStudyBase");
        assert!(pdb.fields.contains(&("Attributes ", 3)));
        assert!(pdb.fields.contains(&("DesignationsAssignment", 3)));
        // TotalHeatGenerationLoad carries `Magnitude ` (kind 15).
        let thgl = find("TotalHeatGenerationLoad");
        assert!(thgl.fields.contains(&("Magnitude ", 15)));
        assert!(thgl.fields.contains(&("TemperatureDependent", 3)));
        // No other field name ends in a space.
        for t in DEFAULT_TYPES {
            for (name, _) in t.fields {
                assert!(
                    name.ends_with(' ') == matches!(*name, "Attributes " | "Magnitude "),
                    "{name}"
                );
            }
        }
    }

    #[test]
    fn selected_field_tables() {
        // ForceLoad: Magnitude, DirectionUnitVector, ActAlongNormal,
        // LimitTarget, PerEntity.
        let force = find("ForceLoad");
        assert_eq!(
            force.fields,
            &[
                ("Magnitude", 15),
                ("DirectionUnitVector", 2),
                ("ActAlongNormal", 5),
                ("LimitTarget", 16),
                ("PerEntity", 5),
            ]
        );
        // A pressure load has only the numeric Magnitude locally; the LoadBase
        // metadata is supplied separately.
        assert_eq!(find("PressureLoad").fields, &[("Magnitude", 15)]);
        // Vector3d: X, Y and Z share the Magnitude kind (doubles).
        let v3 = find("Vector3d");
        assert_eq!(v3.fields, &[("X", 15), ("Y", 15), ("Z", 15)]);
        // A dash means no static names recovered: the field list is empty.
        assert!(find("GeometryIdealizationBase").fields.is_empty());
        assert!(find("Project").fields.is_empty());
        assert!(find("ProjectSimulation").fields.is_empty());
        assert!(find("RigidBody").fields.is_empty());
    }

    #[test]
    fn kind_constants_are_the_native_numbers() {
        assert_eq!(KIND_STRING, 1);
        assert_eq!(KIND_NESTED, 2);
        assert_eq!(KIND_COLLECTION, 3);
        assert_eq!(KIND_ENUM, 4);
        assert_eq!(KIND_BOOLEAN, 5);
        assert_eq!(KIND_DOUBLE, 15);
        assert_eq!(KIND_OBJECT_POINTER, 16);
        assert_eq!(KIND_ID, 21);
        assert_eq!(KIND_VERSION, 22);
        // The table uses the settled kinds for the named examples.
        assert!(find("LoadCase").fields.contains(&("Name", KIND_STRING)));
        assert!(
            find("ConstraintBase")
                .fields
                .contains(&("LoadCaseId", KIND_ID))
        );
        assert!(
            find("SolverStudyBase")
                .fields
                .contains(&("Version", KIND_VERSION))
        );
    }

    #[test]
    fn library_version_parses_to_three_components() {
        assert_eq!(parse_version(LIBRARY_VERSION).unwrap(), [14, 160, 6]);
    }

    #[test]
    fn version_split_needs_exactly_three_fields() {
        // A field count other than three sets all components to −1.
        assert_eq!(parse_version("14.160").unwrap(), [-1, -1, -1]);
        assert_eq!(parse_version("14.160.6.1").unwrap(), [-1, -1, -1]);
        // And the −1 components fail the format check.
        assert!(!version_format_ok([-1, -1, -1]));
        assert!(version_format_ok([14, 160, 6]));
        // Negative components fail the format check with −9991.
        let negative = parse_version("-5.1.2").unwrap();
        assert_eq!(negative, [-5, 1, 2]);
        assert!(!version_format_ok(negative));
        assert_eq!(NEGATIVE_COMPONENT_CODE, -9991);
    }

    #[test]
    fn version_fields_use_signed_prefix_parsing() {
        // A decimal prefix suffices even with trailing text.
        assert_eq!(parse_version("14.160.6beta").unwrap(), [14, 160, 6]);
        assert_eq!(parse_version("14.160beta.6").unwrap(), [14, 160, 6]);
        // A field without digits raises invalid_argument.
        assert_eq!(
            parse_version("14.x.6"),
            Err(VersionParseError::InvalidArgument)
        );
        assert_eq!(
            parse_version("14.x9.6"),
            Err(VersionParseError::InvalidArgument)
        );
        // Signed 32-bit overflow raises out_of_range.
        assert_eq!(
            parse_version("9999999999.1.2"),
            Err(VersionParseError::OutOfRange)
        );
        assert_eq!(parse_version("2147483647.1.2").unwrap(), [2147483647, 1, 2]);
    }

    #[test]
    fn version_comparison_is_major_first() {
        let library = [14, 160, 6];
        // A higher major fails with −9992.
        assert_eq!(
            check_version([15, 0, 0], library),
            VersionCheck::MajorFailure
        );
        assert_eq!(HIGHER_MAJOR_CODE, -9992);
        // A lower major bypasses the newer-version check.
        assert_eq!(
            check_version([13, 999, 999], library),
            VersionCheck::Bypassed
        );
        // An equal major with a higher minor generates the warning (2).
        assert_eq!(
            check_version([14, 161, 0], library),
            VersionCheck::MinorWarning
        );
        assert_eq!(HIGHER_MINOR_WARNING, 2);
        // A higher patch alone does not issue that warning.
        assert_eq!(check_version([14, 160, 7], library), VersionCheck::Ok);
        assert_eq!(check_version([14, 160, 6], library), VersionCheck::Ok);
    }

    #[test]
    fn folder_layout_rules() {
        // A folder without project.json is rejected.
        assert!(!folder_has_project(false));
        assert_eq!(
            MISSING_PROJECT_MESSAGE,
            "folder does not contain project.json"
        );
        // Numbered object documents and relationship documents.
        assert_eq!(object_document_name(0), "0.json");
        assert_eq!(
            relationships_document_name("materials"),
            "materials.relationships.json"
        );
        // A relationships member is valid only with an array `data`.
        assert!(relationships_member_ok(true, true));
        assert!(!relationships_member_ok(false, true));
        assert!(!relationships_member_ok(true, false));
    }

    #[test]
    fn external_file_suffix_rules() {
        // attributes.extension forms a .file.<extension> suffix.
        assert_eq!(external_file_name(Some("smt")), ".file.smt");
        // A bare .file is also handled.
        assert_eq!(external_file_name(None), ".file");
        // Ids are strings even when filenames have numeric stems.
        assert_eq!(id_from_stem("0"), "0");
        assert_eq!(id_from_stem("42"), "42");
    }

    #[test]
    fn future_object_handling() {
        // Known types are not future objects.
        assert_eq!(
            future_object_outcome(true, true),
            FutureObjectOutcome::KnownType
        );
        // An unknown type with a creatable base class is carried forward.
        assert_eq!(
            future_object_outcome(false, true),
            FutureObjectOutcome::CarriedForward
        );
        // An unknown type without a base class is skipped with a warning.
        assert_eq!(
            future_object_outcome(false, false),
            FutureObjectOutcome::SkippedWithWarning
        );
        // A JSON/object type mismatch is skipped with a warning, not an error.
        const { assert!(!TYPE_MISMATCH_IS_ERROR) };
    }

    #[test]
    fn name_level_inventories() {
        assert_eq!(REFERENCE_STYLES.len(), 3);
        assert_eq!(BINARY_SERIALIZERS.len(), 2);
        assert_eq!(MESH_ENCODINGS.len(), 4);
        assert!(MESH_ENCODINGS.contains(&"MeshRunLengthEncoding"));
        assert!(MESH_ENCODINGS.contains(&"MultiBlockMesh"));
        assert_eq!(SEPARATED_WRITER_MEMBERS.len(), 5);
        assert!(SEPARATED_WRITER_MEMBERS.contains(&"datafileattributes"));
    }
}
